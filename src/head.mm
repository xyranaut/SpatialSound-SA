// The head's pose: CoreMotion's headphone motion (AirPods, Beats) through
// recentering, or fed or overridden (internal.h).

#import <CoreMotion/CoreMotion.h>
#import <Foundation/Foundation.h>

#include <cmath>

#include "internal.h"

@interface SSHeadDelegate : NSObject <CMHeadphoneMotionManagerDelegate>
@property(nonatomic, assign) ss::Head* head;
@end

@implementation SSHeadDelegate
- (void)headphoneMotionManagerDidConnect:(CMHeadphoneMotionManager*)manager {
  // (Tracking once its first attitude comes.)
}
- (void)headphoneMotionManagerDidDisconnect:(CMHeadphoneMotionManager*)manager {
  if (self.head) self.head->Lost();
}
@end

namespace ss {

struct Head::Tracker {
  CMHeadphoneMotionManager* manager = nil;
  NSOperationQueue* queue = nil;
  SSHeadDelegate* delegate = nil;
};

Head::Head(bool track, bool yaw_only, Log log) : yaw_only_(yaw_only), log_(std::move(log)) {
  if (!track) return;
  @autoreleasepool {
    // Without the usage text macOS would end the process at the first
    // motion request: tracking stays off.
    if (![NSBundle.mainBundle objectForInfoDictionaryKey:@"NSMotionUsageDescription"]) {
      set_state(SS_HEAD_STATE_UNAVAILABLE);
      if (log_) log_("head tracking off: the app has no NSMotionUsageDescription");
      return;
    }
    CMAuthorizationStatus auth = CMHeadphoneMotionManager.authorizationStatus;
    if (auth == CMAuthorizationStatusDenied || auth == CMAuthorizationStatusRestricted) {
      set_state(SS_HEAD_STATE_DENIED);
      if (log_) log_("head tracking off: Motion is not allowed for this app (System Settings, Privacy & Security)");
      return;
    }
    auto t = std::make_unique<Tracker>();
    t->manager = [[CMHeadphoneMotionManager alloc] init];
    if (!t->manager.deviceMotionAvailable) {
      set_state(SS_HEAD_STATE_UNAVAILABLE);
      if (log_) log_("head tracking off: no headphone motion on this Mac");
      return;
    }
    t->delegate = [[SSHeadDelegate alloc] init];
    t->delegate.head = this;
    t->manager.delegate = t->delegate;
    [t->manager startConnectionStatusUpdates];
    t->queue = [[NSOperationQueue alloc] init];
    t->queue.maxConcurrentOperationCount = 1;
    t->queue.qualityOfService = NSQualityOfServiceUserInteractive;
    set_state(SS_HEAD_STATE_WAITING);
    Head* self = this;
    [t->manager startDeviceMotionUpdatesToQueue:t->queue
                                    withHandler:^(CMDeviceMotion* motion, NSError* error) {
                                      if (error) {
                                        if (error.code == CMErrorMotionActivityNotAuthorized) {
                                          self->set_state(SS_HEAD_STATE_DENIED);
                                          if (self->log_) self->log_("head tracking off: Motion was not allowed");
                                        }
                                        return;
                                      }
                                      if (!motion) return;
                                      CMQuaternion q = motion.attitude.quaternion;
                                      if (self->state() == SS_HEAD_STATE_WAITING && self->log_)
                                        self->log_("head tracking: following the headphones");
                                      self->Feed({float(q.w), float(q.x), float(q.y), float(q.z)}, motion.timestamp);
                                    }];
    tracker_ = std::move(t);
    if (log_) log_("head tracking: waiting for headphones with motion (AirPods, Beats)");
  }
}

Head::~Head() {
  if (!tracker_) return;
  @autoreleasepool {
    [tracker_->manager stopDeviceMotionUpdates];
    [tracker_->manager stopConnectionStatusUpdates];
    tracker_->manager.delegate = nil;
    tracker_->delegate.head = nullptr;
    [tracker_->queue waitUntilAllOperationsAreFinished];
    tracker_.reset();
  }
}

void Head::Publish(const Quat& q) {
  seq_.fetch_add(1, std::memory_order_acq_rel);
  q_[0].store(q.w, std::memory_order_relaxed);
  q_[1].store(q.x, std::memory_order_relaxed);
  q_[2].store(q.y, std::memory_order_relaxed);
  q_[3].store(q.z, std::memory_order_relaxed);
  seq_.fetch_add(1, std::memory_order_release);
}

Quat Head::Current() const {
  for (;;) {
    uint32_t s = seq_.load(std::memory_order_acquire);
    if (s & 1) continue;
    const std::atomic<float>* a = overridden_.load(std::memory_order_relaxed) ? ov_ : q_;
    Quat q{a[0].load(std::memory_order_relaxed), a[1].load(std::memory_order_relaxed),
           a[2].load(std::memory_order_relaxed), a[3].load(std::memory_order_relaxed)};
    std::atomic_thread_fence(std::memory_order_acquire);
    if (seq_.load(std::memory_order_relaxed) == s) return q;
  }
}

void Head::Feed(const Quat& attitude, double time) {
  std::lock_guard<std::mutex> l(mu_);
  if (recenter_.exchange(false)) rc_.Recenter();
  Quat rel = rc_.Update(attitude, time);
  if (yaw_only_) rel = YawOnly(rel);
  Publish(rel);
  if (state_.load() != SS_HEAD_STATE_TRACKING) set_state(SS_HEAD_STATE_TRACKING);
}

void Head::Lost() {
  std::lock_guard<std::mutex> l(mu_);
  rc_.Recenter();
  Publish({});
  set_state(SS_HEAD_STATE_WAITING);
  if (log_) log_("head tracking: the headphones went away");
}

void Head::Recenter() { recenter_ = true; }

void Head::Override(float yaw, float pitch, float roll) {
  std::lock_guard<std::mutex> l(mu_);
  if (std::isnan(yaw)) {
    overridden_ = false;
    return;
  }
  Quat q = FromAngles(yaw, std::isnan(pitch) ? 0 : pitch, std::isnan(roll) ? 0 : roll);
  seq_.fetch_add(1, std::memory_order_acq_rel);
  ov_[0].store(q.w, std::memory_order_relaxed);
  ov_[1].store(q.x, std::memory_order_relaxed);
  ov_[2].store(q.y, std::memory_order_relaxed);
  ov_[3].store(q.z, std::memory_order_relaxed);
  overridden_.store(true, std::memory_order_relaxed);
  seq_.fetch_add(1, std::memory_order_release);
}

ss_head_state Head::state() const {
  return overridden_.load(std::memory_order_relaxed) ? SS_HEAD_STATE_OVERRIDDEN : ss_head_state(state_.load());
}

void Head::set_state(ss_head_state s) { state_.store(int(s)); }

}  // namespace ss
