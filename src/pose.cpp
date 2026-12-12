#include "pose.h"

#include <algorithm>
#include <cmath>

namespace ss {
namespace {

constexpr float kDeg = 57.29577951308232f;  // degrees per radian

Quat Axis(float x, float y, float z, float radians) {
  float s = std::sin(radians / 2);
  return {std::cos(radians / 2), x * s, y * s, z * s};
}

}  // namespace

Quat Mul(const Quat& a, const Quat& b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat Conj(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }

Quat Normalize(const Quat& q) {
  float n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (!(n > 1e-12f) || !std::isfinite(n)) return {};
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}

Quat Slerp(Quat a, const Quat& b, float t) {
  float d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  if (d < 0) {
    a = {-a.w, -a.x, -a.y, -a.z};
    d = -d;
  }
  if (d > 0.9995f) {  // nearly the same: a straight line is as good
    return Normalize({a.w + (b.w - a.w) * t, a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
                      a.z + (b.z - a.z) * t});
  }
  float th = std::acos(std::min(d, 1.0f)), s = std::sin(th);
  float ka = std::sin((1 - t) * th) / s, kb = std::sin(t * th) / s;
  return Normalize({a.w * ka + b.w * kb, a.x * ka + b.x * kb, a.y * ka + b.y * kb, a.z * ka + b.z * kb});
}

float AngleBetween(const Quat& a, const Quat& b) {
  float d = std::fabs(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z);
  return 2 * std::acos(std::min(d, 1.0f)) * kDeg;
}

Vec Rotate(const Quat& q, const Vec& v) {
  // v + 2w (u x v) + 2 u x (u x v), u = (x, y, z)
  float tx = 2 * (q.y * v.z - q.z * v.y), ty = 2 * (q.z * v.x - q.x * v.z), tz = 2 * (q.x * v.y - q.y * v.x);
  return {v.x + q.w * tx + (q.y * tz - q.z * ty), v.y + q.w * ty + (q.z * tx - q.x * tz),
          v.z + q.w * tz + (q.x * ty - q.y * tx)};
}

// Turning right is a negative turn about z (up); looking up a positive
// one about x (right); right ear down a positive one about y (forward).
Quat FromAngles(float yaw, float pitch, float roll) {
  return Normalize(Mul(Mul(Axis(0, 0, 1, -yaw / kDeg), Axis(1, 0, 0, pitch / kDeg)), Axis(0, 1, 0, roll / kDeg)));
}

// R = Rz(psi) Rx(theta) Ry(phi): R21 = sin theta, R20 = -cos theta sin phi,
// R22 = cos theta cos phi, R01 = -sin psi cos theta, R11 = cos psi cos theta.
void ToAngles(const Quat& q, float* yaw, float* pitch, float* roll) {
  float r01 = 2 * (q.x * q.y - q.w * q.z), r11 = 1 - 2 * (q.x * q.x + q.z * q.z);
  float r20 = 2 * (q.x * q.z - q.w * q.y), r21 = 2 * (q.y * q.z + q.w * q.x);
  float r22 = 1 - 2 * (q.x * q.x + q.y * q.y);
  *pitch = std::asin(std::clamp(r21, -1.0f, 1.0f)) * kDeg;
  *roll = std::atan2(-r20, r22) * kDeg;
  *yaw = -std::atan2(-r01, r11) * kDeg;
}

Quat YawOnly(const Quat& q) {
  // The heading of the head's forward (y) axis.
  Vec f = Rotate(q, {0, 1, 0});
  if (std::fabs(f.x) < 1e-6f && std::fabs(f.y) < 1e-6f) f = Rotate(q, {0, 0, -1});  // looking straight up or down
  float psi = std::atan2(-f.x, f.y);  // about z, counter-clockwise
  return Axis(0, 0, 1, psi);
}

bool Direction(const Quat& head, const Vec& v, float* azimuth, float* elevation, float* distance) {
  float d = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  if (!(d > 1e-6f) || !std::isfinite(d)) return false;
  Vec h = Rotate(Conj(head), v);  // into the head's frame
  *azimuth = std::atan2(h.x, h.y) * kDeg;
  *elevation = std::atan2(h.z, std::sqrt(h.x * h.x + h.y * h.y)) * kDeg;
  *distance = d;
  return true;
}

Quat Recenterer::Update(const Quat& attitude, double time) {
  Quat q = Normalize(attitude);
  if (!have_ref_) {
    have_ref_ = true;
    ref_ = anchor_ = q;
    last_ = steady_since_ = time;
    return {};
  }
  double dt = std::clamp(time - last_, 0.0, 0.25);
  last_ = time;
  if (AngleBetween(q, anchor_) > kSteadyDegrees) {
    anchor_ = q;
    steady_since_ = time;
  }
  Quat rel = Normalize(Mul(Conj(ref_), q));
  float yaw, pitch, roll;
  ToAngles(rel, &yaw, &pitch, &roll);
  if (time - steady_since_ >= kSteadySeconds && std::fabs(yaw) < kAheadDegrees && dt > 0) {
    ref_ = Slerp(ref_, q, float(1 - std::exp(-dt / kPullSeconds)));
    rel = Normalize(Mul(Conj(ref_), q));
  }
  return rel;
}

}  // namespace ss
