# SpatialSound for SA (Apple)

Sound that lives in the world, for SA on the Mac: echoes and reverb shaped by
the streets and rooms around you, sound muffled by walls and finding its way
round them, binaural 3D sound that follows your head with AirPods, and the
effects of being underwater, hurt or caught by a blast.

It's built for [MacAndreas](https://github.com/Mac-Andreas/app), which runs
the PC game natively on the Mac, using Apple's own audio frameworks. The idea
comes from [Rebound](https://libertycity.net/files/gta-san-andreas/247569-rebound-spatial-audio-for-san-andreas.html)
by MadeshaD, a Windows plugin built on Valve's Steam Audio. SpatialSound is
its own work for the Mac, not a port.

**Status: version 0.1, the 3D sound.** Each sound in 3D on headphones
with Apple's spatial audio, following your head with AirPods, and Doppler
for games that don't make their own. The space, occlusion and the game's
state come next (the plan below).

## What it does

| Effect | What you hear | How |
|---|---|---|
| **3D sound** | Each sound where it is: in front of you, behind you, above. With AirPods it stays put as you turn your head | Apple's head-related transfer functions (HRTF) per sound; head tracking from the AirPods' motion sensors |
| **Echoes and reverb** | A tunnel booms, an alley rings, an open desert is dry. Reflections come back from the walls that make them | The space around you is measured with the game's own collision: rays cast all around give its size and how hard its surfaces are, and set early reflections and the reverb's tail |
| **Occlusion** | A sound behind a wall is muffled. Round a corner it reaches you through the opening, and through a thin door it's dull | A line of sight to each sound; when blocked, lower volume and fewer highs, then a search for the nearest way round |
| **Doppler** | A passing car's pitch falls as it goes by | The sound's speed against yours |
| **Underwater** | Everything muffled and close, the radio too | A low-pass filter and lower levels while the camera is underwater |
| **Hurt** | As health falls the highs fade, the bass grows and lingers, and a ringing rises | Follows the player's health |
| **Blast** | An explosion nearby muffles everything and leaves your ears ringing, more the closer and harder it hit | Follows the explosion's distance and the damage taken |

## How it fits in

The game plays its sounds through DirectSound, including the positional 3D
ones. MacAndreas already turns those calls into its own audio mixer, which
knows every sound's place and the listener's. SpatialSound is a macOS library
that MacAndreas's mixer hands the positional sounds to:

- **MacAndreas passes in:** the listener (camera) and each sound's position
  and speed, the sound itself, and the game's state (health, underwater,
  explosions). It also passes a way to cast rays through the game's
  collision.
- **SpatialSound gives back:** the mixed binaural sound, with the space's
  reflections and reverb.

`include/spatialsound.h` is that interface.

## Version 0.1

- **One AUSpatialMixer, pulled by the game's mixer.** Each sound is one of
  its inputs (64 by default), fed the game's mono samples; the result is
  added to the game's own stereo mix. No audio device of its own, so one
  clock and the game's output as it was.
- **Where each sound is:** its direction from the listener, turned by the
  head's pose, is the input's azimuth and elevation. The AU's distance
  attenuation and reverb are off: the game's volume already has the
  distance in it. A sound straight ahead comes out at equal power, so the
  level stays the game's.
- **Headphones:** made 3D only on headphones (Bluetooth, or the headphone
  jack), followed as the output changes; on speakers the game pans as
  before, unless `SS_SPEAKERS` asks for Apple's speaker rendering.
- **Head tracking** (`SS_HEAD_TRACKING`): AirPods' and Beats' motion through
  CoreMotion (macOS 14). The way you face when it starts is ahead; holding
  your head still near ahead slowly brings ahead back to it (AirPods' yaw
  drifts), and `ss_head_recenter` does it at once. The app needs
  `NSMotionUsageDescription` in its Info.plist; without it, or without
  permission, tracking stays off. `SS_HEAD_YAW_ONLY` follows only turning.
- **Doppler** (`SS_DOPPLER`): `ss_voice_pitch` gives each sound's pitch ratio
  from its velocity and the listener's; the game's mixer resamples by it
  (its resampler is where a game's own Doppler goes too).

### Building

```sh
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
cmake --install build --prefix out   # out/include/spatialsound.h, out/lib/libspatialsound.a
```

A game links `libspatialsound.a` with AudioToolbox, CoreAudio, CoreMotion
and Foundation. `build/ss-render out.wav` renders noise going round the
head to listen to; `build/ss-render --bench` times 47 sounds.

### Measured (offline, an M1)

| | |
|---|---|
| A sound at the right | right ear 16 dB louder, first by 0.73 ms |
| 30 degrees right | 10 dB, 0.23 ms |
| Behind | both ears equal, about 5 dB below ahead, 4-8 kHz 4.8 dB lower |
| Above and below | the spectra differ (up to 3 dB a band) |
| Head turned 30 right | a sound ahead heard as 30 to the left |
| 47 sounds | 0.1 to 0.9 ms per 1024 frames (21 ms), the Mac idle to busy |

## Plan

1. 3D sound with head tracking, and Doppler.
2. The space: rays through the game's collision, reverb and early
   reflections; occlusion and paths round walls.
3. Underwater, hurt and blast.
4. Settings in MacAndreas (each effect on or off, the reverb's strength) and
   tuning against the game.

## Licence

MIT (`LICENSE`).
