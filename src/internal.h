// SpatialSound's parts, for engine.cpp.
#pragma once

#include <dispatch/dispatch.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "pose.h"
#include "spatialsound.h"

namespace ss {

using Log = std::function<void(const std::string&)>;

// The head's pose for the mixer: tracked (head.mm, CoreMotion's headphone
// motion), fed (ss_head_pose) or overridden. Published through a seqlock:
// the mixer's thread reads it without waiting.
class Head {
 public:
  Head(bool track, bool yaw_only, Log log);
  ~Head();
  // The pose to render with now (mixer's thread).
  Quat Current() const;
  // An attitude from the tracker or ss_head_pose (any thread).
  void Feed(const Quat& attitude, double time);
  void Lost();  // the headphones went away: straight ahead until they're back
  void Recenter();
  // Degrees (ss_head_override); NaN yaw: tracking again.
  void Override(float yaw, float pitch, float roll);
  ss_head_state state() const;
  void set_state(ss_head_state s);

 private:
  void Publish(const Quat& q);
  bool yaw_only_;
  Log log_;
  std::mutex mu_;  // Feed's recentering
  Recenterer rc_;
  std::atomic<bool> recenter_{false};
  mutable std::atomic<uint32_t> seq_{0};
  std::atomic<float> q_[4] = {1, 0, 0, 0};
  std::atomic<bool> overridden_{false};
  std::atomic<float> ov_[4] = {1, 0, 0, 0};
  std::atomic<int> state_{SS_HEAD_STATE_OFF};
  struct Tracker;  // CoreMotion's side (head.mm)
  std::unique_ptr<Tracker> tracker_;
};

// The default output device and what it is (route.cpp), followed with
// CoreAudio's property listeners.
class Route {
 public:
  explicit Route(Log log);
  ~Route();
  ss_output Current() const { return ss_output(current_.load(std::memory_order_relaxed)); }

 private:
  void Update();
  Log log_;
  dispatch_queue_t queue_ = nullptr;  // the listeners' (Update runs only there)
  void* listener_ = nullptr;          // the listener block
  uint32_t device_ = 0;               // the one whose data source is listened to
  bool logged_ = false;
  std::atomic<int> current_{SS_OUTPUT_HEADPHONES};
};

}  // namespace ss
