// SpatialSound: 3D sound for a game's own audio mixer on macOS (Apple's
// spatial audio, head tracking with AirPods). Version 0.1: the sounds
// around you in 3D (HRTF), following your head, with optional Doppler.
// The space (echoes, occlusion: ss_config.raycast) and the game's state
// (ss_state) are in the interface for later versions and not used yet.
//
// The host's mixer keeps mixing everything else (music, the interface,
// voices it doesn't hand over) and hands each positional sound to
// SpatialSound as mono samples, with its gain already applied; SpatialSound
// adds the binaural result to the host's stereo mix. It renders through one
// AUSpatialMixer pulled by the host (no audio device of its own, the host's
// clock), so the host keeps its output.
//
// Units: metres and seconds. Positions are in the host's world frame,
// right-handed with z up (a game's x east, y north, z up, say); the
// listener's forward and up vectors say how the listener faces in it.
// Samples: 32-bit float, mono in, interleaved stereo out.
//
// Threads: ss_listener, ss_state, ss_voice, ss_voice_pitch, ss_voice_end and
// ss_mix are called from one thread, the host's mixer (they are real-time
// safe: no locks, no allocation once running). ss_spatialising, the ss_head_*
// calls and ss_stats may be called from any thread. Head tracking and the
// audio route are followed on SpatialSound's own threads.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SS_VERSION "0.1.0"

typedef struct ss_engine ss_engine;

typedef struct {
  float x, y, z;
} ss_vec3;

// The game's collision, for the space around the listener and the way from
// a sound to it (version 0.2): true if the segment from `from` to `to` hits
// something, with where (`hit`), the surface's normal and how hard it is
// (0 soft grass .. 1 concrete or metal).
typedef bool (*ss_raycast_fn)(void* user, ss_vec3 from, ss_vec3 to, ss_vec3* hit, ss_vec3* normal,
                              float* hardness);

// One line about what SpatialSound is doing (head tracking found, the
// output changed...), from any thread; no newline at the end.
typedef void (*ss_log_fn)(void* user, const char* line);

// ss_config.flags
enum {
  // Follow the listener's head with motion-sensing headphones (AirPods,
  // Beats). Needs NSMotionUsageDescription in the host app's Info.plist
  // (without it, tracking stays off) and the user's permission.
  SS_HEAD_TRACKING = 1u << 0,
  // Only the head's turning left and right, not nodding or tilting.
  SS_HEAD_YAW_ONLY = 1u << 1,
  // Doppler from the velocities: ss_voice_pitch gives the ratio the host
  // resamples each sound by. Off: ss_voice_pitch is always 1 (a host whose
  // game applies Doppler itself).
  SS_DOPPLER = 1u << 2,
  // Spatialise on speakers too (Apple's rendering for the Mac's built-in
  // speakers, or for the output's channel layout), not only on headphones.
  SS_SPEAKERS = 1u << 3,
};

typedef enum {
  SS_ALGORITHM_AUTO = 0,  // Apple's spatial audio for the output in use (the cheapest)
  SS_ALGORITHM_HRTFHQ = 1,
  SS_ALGORITHM_HRTF = 2,
} ss_algorithm;

typedef enum {
  SS_OUTPUT_AUTO = 0,  // the Mac's default output device, followed as it changes
  SS_OUTPUT_HEADPHONES = 1,
  SS_OUTPUT_SPEAKERS = 2,  // the Mac's built-in speakers
  SS_OUTPUT_EXTERNAL = 3,  // other speakers
} ss_output;

typedef struct {
  float sample_rate;      // the host mixer's
  uint32_t max_voices;    // sounds at once; 0: 64
  uint32_t max_frames;    // the most frames one ss_mix is given; 0: 1024
  uint32_t flags;         // SS_*
  ss_algorithm algorithm;
  ss_output output;
  float doppler_factor;   // with SS_DOPPLER: 1 real, 2 twice as strong...
  float speed_of_sound;   // m/s; 0: 343
  ss_raycast_fn raycast;  // (version 0.2; may be null)
  ss_log_fn log;          // may be null
  void* user;             // for raycast and log
} ss_config;

// Null if it can't run (no AUSpatialMixer, a bad config): the host keeps
// its own panning.
ss_engine* ss_create(const ss_config* config);
void ss_destroy(ss_engine* engine);

// The listener (the camera) now: where, facing `forward` with `up` up
// (both in the world frame; normalised here), moving at `velocity`.
void ss_listener(ss_engine* engine, ss_vec3 position, ss_vec3 forward, ss_vec3 up, ss_vec3 velocity);

// The game's state (version 0.3; stored, not used yet): health 0..1, the
// camera underwater, and an explosion's distance (metres; negative: none)
// and the damage it did 0..1.
void ss_state(ss_engine* engine, float health, bool underwater, float blast_distance, float blast_damage);

// A positional sound (by the host's id for it) now: where it is, how fast
// it moves, its gain (linear: 1 keeps the samples as they are; the host's
// distance attenuation is already in its samples, SpatialSound adds none).
// False if there's no room for another sound (max_voices): the host mixes
// that one itself.
bool ss_voice(ss_engine* engine, uint32_t id, ss_vec3 position, ss_vec3 velocity, float gain);
// The ratio the host resamples the sound by for its next samples (Doppler:
// above 1 approaching, below 1 going away): 1 without SS_DOPPLER.
float ss_voice_pitch(ss_engine* engine, uint32_t id);
// The sound is gone (stopped, finished): its place is free.
void ss_voice_end(ss_engine* engine, uint32_t id);

// Mixes `frames` frames: each sound's mono samples in (`inputs[i]` for
// `ids[i]`, each given to ss_voice before), the stereo result added to
// `out`. Sounds not listed are silent this time but kept. A sound straight
// ahead comes out at equal power (each ear 3 dB below its samples).
void ss_mix(ss_engine* engine, const uint32_t* ids, const float* const* inputs, uint32_t voices, float* out,
            uint32_t frames);

// Whether sounds are being made 3D now: on headphones, or anywhere with
// SS_SPEAKERS. False: the host may pan its sounds itself (ss_mix still
// works, as on headphones).
bool ss_spatialising(const ss_engine* engine);

typedef enum {
  SS_HEAD_STATE_OFF = 0,          // not asked for (no SS_HEAD_TRACKING)
  SS_HEAD_STATE_UNAVAILABLE = 1,  // no headphone motion on this Mac, or no NSMotionUsageDescription
  SS_HEAD_STATE_DENIED = 2,       // the user said no (System Settings, Privacy, Motion)
  SS_HEAD_STATE_WAITING = 3,      // no motion headphones connected
  SS_HEAD_STATE_TRACKING = 4,
  SS_HEAD_STATE_OVERRIDDEN = 5,   // ss_head_override is in force
} ss_head_state;

// The head's pose given here instead of tracked (tests, a simulated head):
// degrees, yaw > 0 turned right, pitch > 0 looking up, roll > 0 tilted to
// the right (right ear down). NaN for yaw: back to tracking.
void ss_head_override(ss_engine* engine, float yaw, float pitch, float roll);
// The head's attitude from elsewhere (the host's own tracker, tests), as
// CoreMotion gives it for headphones: a unit quaternion (w, x, y, z) in a
// right-handed frame, x right, y forward, z up, at `time` seconds. It goes
// through the same recentering as the tracked one.
void ss_head_pose(ss_engine* engine, float w, float x, float y, float z, double time);
// The way the head faces now becomes straight ahead.
void ss_head_recenter(ss_engine* engine);

typedef struct {
  uint32_t voices;        // rendered by the last ss_mix
  uint32_t refused;       // ss_voice calls refused for want of room, in all
  uint32_t mixes;         // ss_mix calls, in all
  float mix_ms_avg;       // time per ss_mix (smoothed over about a second)
  float mix_ms_max;       // the longest since the last ss_stats
  ss_head_state head;
  float head_yaw, head_pitch, head_roll;  // degrees (as ss_head_override), applied now
  ss_output output;       // the output rendered for
  bool spatialising;
  ss_algorithm algorithm;
  bool personalized_hrtf;  // Apple's personalised spatial audio in use
  float trim_db;           // the level matching (equal power ahead)
} ss_statistics;
void ss_stats(ss_engine* engine, ss_statistics* stats);

const char* ss_head_state_name(ss_head_state state);
const char* ss_output_name(ss_output output);

#ifdef __cplusplus
}
#endif
