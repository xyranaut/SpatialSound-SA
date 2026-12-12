// The head's pose: quaternions, the friendly angles, where a sound is
// relative to the head, and recentering. Pure maths, no Apple frameworks
// (tests/pose_test.cpp feeds it quaternions).
//
// Frames are right-handed with x right, y forward, z up: the listener's
// (from ss_listener's forward and up) and the head's (CoreMotion's for
// headphones). A pose is the rotation taking head-frame vectors into the
// listener's frame; the identity is the head facing the listener's forward.
#pragma once

#include <cstdint>

namespace ss {

struct Vec {
  float x = 0, y = 0, z = 0;
};

struct Quat {
  float w = 1, x = 0, y = 0, z = 0;
};

Quat Mul(const Quat& a, const Quat& b);
Quat Conj(const Quat& q);
Quat Normalize(const Quat& q);
// Spherical interpolation from a (t 0) to b (t 1), the short way round.
Quat Slerp(Quat a, const Quat& b, float t);
// The angle in degrees between two poses.
float AngleBetween(const Quat& a, const Quat& b);
Vec Rotate(const Quat& q, const Vec& v);

// The friendly angles (degrees; ss_head_override's): yaw > 0 turned right,
// pitch > 0 looking up, roll > 0 right ear down. Applied yaw, then pitch,
// then roll (about the head's own axes as it turns).
Quat FromAngles(float yaw, float pitch, float roll);
void ToAngles(const Quat& q, float* yaw, float* pitch, float* roll);
// Only the turning of `q` (its yaw).
Quat YawOnly(const Quat& q);

// A direction in the listener's frame, as the head with pose `head` hears
// it: azimuth (degrees, > 0 to the right, -180..180), elevation (degrees,
// > 0 above) and length. A zero vector gives false.
bool Direction(const Quat& head, const Vec& v, float* azimuth, float* elevation, float* distance);

// Follows a tracked attitude relative to a reference: the first attitude
// (or the one after Recenter) is straight ahead. Yaw drifts on headphones
// (no compass), so while the head is held still within 20 degrees of
// ahead for 5 seconds the reference is pulled towards it (a time constant
// of 20 seconds): looking away on purpose, or moving, leaves it be.
class Recenterer {
 public:
  static constexpr float kSteadyDegrees = 5.0f;  // still: within this of where it settled
  static constexpr double kSteadySeconds = 5.0;
  static constexpr float kAheadDegrees = 20.0f;
  static constexpr double kPullSeconds = 20.0;

  // The pose (relative to the reference) for an attitude at `time`.
  Quat Update(const Quat& attitude, double time);
  void Recenter() { have_ref_ = false; }
  bool referenced() const { return have_ref_; }
  const Quat& reference() const { return ref_; }

 private:
  bool have_ref_ = false;
  Quat ref_, anchor_;
  double last_ = 0, steady_since_ = 0;
};

}  // namespace ss
