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

**Status: being designed.** The plan is below. The code is to come.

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

## Plan

1. 3D sound with head tracking, and Doppler.
2. The space: rays through the game's collision, reverb and early
   reflections; occlusion and paths round walls.
3. Underwater, hurt and blast.
4. Settings in MacAndreas (each effect on or off, the reverb's strength) and
   tuning against the game.

## Licence

MIT (`LICENSE`).
