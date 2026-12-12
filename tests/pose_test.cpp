// pose_test: the head's pose maths (src/pose.h), fed quaternions as
// CoreMotion gives them for headphones (right-handed, x right, y forward,
// z up): the friendly angles both ways, where a sound is heard as the head
// turns, nods and tilts, yaw only, and recentering (by hand, and the slow
// pull towards a head held still near ahead, but not when looking away or
// moving).

#include <cmath>
#include <cstdio>

#include "pose.h"

using namespace ss;

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                   \
  do {                                                                                \
    if (!(cond)) {                                                                    \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      g_failures++;                                                                   \
    }                                                                                 \
  } while (0)

bool Close(float a, float b, float tol = 0.05f) { return std::fabs(a - b) <= tol; }

// About an axis, counter-clockwise looking down it (right-handed), degrees.
Quat About(float x, float y, float z, float deg) {
  float h = deg * float(M_PI) / 360;
  return {std::cos(h), x * std::sin(h), y * std::sin(h), z * std::sin(h)};
}

void Heard(const Quat& head, Vec v, float* az, float* el) {
  float d;
  CHECK(Direction(head, v, az, el, &d));
}

}  // namespace

int main() {
  // The angles both ways.
  for (float yaw = -170; yaw <= 170; yaw += 34)
    for (float pitch = -80; pitch <= 80; pitch += 20)
      for (float roll = -170; roll <= 170; roll += 34) {
        float y, p, r;
        ToAngles(FromAngles(yaw, pitch, roll), &y, &p, &r);
        CHECK(Close(y, yaw, 0.05f) && Close(p, pitch, 0.05f) && Close(r, roll, 0.05f));
      }
  // As CoreMotion has them: turning left is counter-clockwise about z.
  {
    float y, p, r;
    ToAngles(About(0, 0, 1, 30), &y, &p, &r);  // turned left 30
    CHECK(Close(y, -30) && Close(p, 0) && Close(r, 0));
    ToAngles(About(1, 0, 0, 20), &y, &p, &r);  // nose up 20
    CHECK(Close(y, 0) && Close(p, 20) && Close(r, 0));
    ToAngles(About(0, 1, 0, 15), &y, &p, &r);  // right ear down 15
    CHECK(Close(y, 0) && Close(p, 0) && Close(r, 15));
  }

  // Where a sound is heard.
  float az, el;
  Heard({}, {0, 1, 0}, &az, &el);
  CHECK(Close(az, 0) && Close(el, 0));
  Heard({}, {1, 0, 0}, &az, &el);
  CHECK(Close(az, 90) && Close(el, 0));
  Heard({}, {-1, 0, 0}, &az, &el);
  CHECK(Close(az, -90));
  Heard({}, {0, -1, 0}, &az, &el);
  CHECK(Close(std::fabs(az), 180));
  Heard({}, {0, 1, 1}, &az, &el);
  CHECK(Close(az, 0) && Close(el, 45));
  // Head turned right 30: a sound ahead is 30 to the left; one 30 to the
  // right is ahead.
  Quat right30 = About(0, 0, 1, -30);
  Heard(right30, {0, 1, 0}, &az, &el);
  CHECK(Close(az, -30) && Close(el, 0));
  Heard(right30, {std::sin(0.5236f), std::cos(0.5236f), 0}, &az, &el);
  CHECK(Close(az, 0, 0.1f));
  // Looking up 20: a sound ahead is 20 below.
  Heard(About(1, 0, 0, 20), {0, 1, 0}, &az, &el);
  CHECK(Close(az, 0) && Close(el, -20));
  // Right ear down 30: a sound at the right (at the old ear's height) is
  // above the right ear now; one ahead stays ahead.
  Heard(About(0, 1, 0, 30), {1, 0, 0}, &az, &el);
  CHECK(Close(az, 90) && Close(el, 30));
  Heard(About(0, 1, 0, 30), {0, 1, 0}, &az, &el);
  CHECK(Close(az, 0) && Close(el, 0));
  // A zero vector has no direction.
  {
    float d;
    CHECK(!Direction({}, {0, 0, 0}, &az, &el, &d));
  }

  // Yaw only: of turned right 40 and looking up 25, only the turn.
  {
    float y, p, r;
    ToAngles(YawOnly(FromAngles(40, 25, 10)), &y, &p, &r);
    CHECK(Close(y, 40, 0.5f) && Close(p, 0) && Close(r, 0));
  }

  // Recentering: the first attitude is ahead, whatever it is.
  {
    Recenterer rc;
    Quat start = FromAngles(50, 10, -5);
    Quat q = rc.Update(start, 0);
    float y, p, r;
    ToAngles(q, &y, &p, &r);
    CHECK(Close(y, 0) && Close(p, 0) && Close(r, 0));
    // Turned 30 right of where it started: 30 right.
    q = rc.Update(Mul(start, FromAngles(30, 0, 0)), 0.02);
    ToAngles(q, &y, &p, &r);
    CHECK(Close(y, 30, 0.1f) && Close(p, 0, 0.1f) && Close(r, 0, 0.1f));
    // By hand: there is ahead now.
    rc.Recenter();
    q = rc.Update(Mul(start, FromAngles(30, 0, 0)), 0.04);
    ToAngles(q, &y, &p, &r);
    CHECK(Close(y, 0));
  }
  // Held still 10 degrees right (drift) for 30 s at 50 Hz: pulled back
  // after 5 s with a 20 s time constant (10 e^(-25/20) = 2.9 degrees).
  {
    Recenterer rc;
    rc.Update({}, 0);
    float y = 0, p, r;
    for (int i = 1; i <= 1500; i++) ToAngles(rc.Update(FromAngles(10, 0, 0), i * 0.02), &y, &p, &r);
    std::printf("held 10 degrees right for 30 s: %.2f degrees left\n", y);
    CHECK(y > 2.0f && y < 4.0f);
  }
  // Looking 40 degrees away on purpose: left be.
  {
    Recenterer rc;
    rc.Update({}, 0);
    float y = 0, p, r;
    for (int i = 1; i <= 1500; i++) ToAngles(rc.Update(FromAngles(40, 0, 0), i * 0.02), &y, &p, &r);
    CHECK(Close(y, 40, 0.1f));
  }
  // Moving (10 degrees either way, every 2 s): never still for 5 s, left be.
  {
    Recenterer rc;
    rc.Update({}, 0);
    float y = 0, p, r;
    for (int i = 1; i <= 1500; i++) {
      float at = (i / 100) % 2 ? 10.0f : -10.0f;
      ToAngles(rc.Update(FromAngles(at, 0, 0), i * 0.02), &y, &p, &r);
    }
    CHECK(Close(std::fabs(y), 10, 0.1f));
  }
  // Slerp and the angle between poses.
  CHECK(Close(AngleBetween(FromAngles(0, 0, 0), FromAngles(90, 0, 0)), 90, 0.1f));
  CHECK(Close(AngleBetween(Slerp(FromAngles(0, 0, 0), FromAngles(90, 0, 0), 0.5f), FromAngles(45, 0, 0)), 0, 0.1f));

  if (g_failures) {
    std::fprintf(stderr, "pose_test: %d failure(s)\n", g_failures);
    return 1;
  }
  std::printf("pose_test: ok\n");
  return 0;
}
