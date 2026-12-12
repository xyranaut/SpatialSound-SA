// The default output device and what it is: headphones (Bluetooth, or the
// built-in output's headphone jack), the built-in speakers, or other
// speakers. Followed with CoreAudio's property listeners (on a queue of
// its own), read by the mixer without waiting.

#include <Block.h>
#include <CoreAudio/CoreAudio.h>
#include <dispatch/dispatch.h>

#include <cctype>
#include <cstdio>

#include "internal.h"

namespace ss {
namespace {

const AudioObjectPropertyAddress kDefaultOutput = {kAudioHardwarePropertyDefaultOutputDevice,
                                                   kAudioObjectPropertyScopeGlobal,
                                                   kAudioObjectPropertyElementMain};
const AudioObjectPropertyAddress kDataSource = {kAudioDevicePropertyDataSource, kAudioObjectPropertyScopeOutput,
                                                kAudioObjectPropertyElementMain};

template <typename T>
bool Get(AudioObjectID o, AudioObjectPropertySelector sel, AudioObjectPropertyScope scope, T* out) {
  AudioObjectPropertyAddress a = {sel, scope, kAudioObjectPropertyElementMain};
  UInt32 size = sizeof(T);
  return AudioObjectHasProperty(o, &a) && AudioObjectGetPropertyData(o, &a, 0, nullptr, &size, out) == noErr;
}

std::string Name(AudioObjectID dev) {
  CFStringRef s = nullptr;
  if (!Get(dev, kAudioObjectPropertyName, kAudioObjectPropertyScopeGlobal, &s) || !s) return "?";
  char buf[256];
  std::string n = CFStringGetCString(s, buf, sizeof buf, kCFStringEncodingUTF8) ? buf : "?";
  CFRelease(s);
  return n;
}

std::string FourCC(UInt32 v) {
  char c[5] = {char(v >> 24), char(v >> 16), char(v >> 8), char(v), 0};
  for (int i = 0; i < 4; i++)
    if (c[i] < 32 || c[i] > 126) c[i] = '?';
  return c;
}

}  // namespace

Route::Route(Log log) : log_(std::move(log)) {
  queue_ = dispatch_queue_create("spatialsound.route", DISPATCH_QUEUE_SERIAL);
  Route* self = this;
  listener_ = Block_copy(^(UInt32, const AudioObjectPropertyAddress*) { self->Update(); });
  AudioObjectAddPropertyListenerBlock(kAudioObjectSystemObject, &kDefaultOutput, queue_,
                                      (AudioObjectPropertyListenerBlock)listener_);
  dispatch_sync(queue_, ^{ self->Update(); });
}

Route::~Route() {
  auto block = (AudioObjectPropertyListenerBlock)listener_;
  AudioObjectRemovePropertyListenerBlock(kAudioObjectSystemObject, &kDefaultOutput, queue_, block);
  Route* self = this;
  dispatch_sync(queue_, ^{
    if (self->device_) AudioObjectRemovePropertyListenerBlock(self->device_, &kDataSource, self->queue_, block);
    self->device_ = 0;
  });
  dispatch_sync(queue_, ^{});  // (a change already queued has run)
  Block_release(block);
  dispatch_release(queue_);
}

// On queue_.
void Route::Update() {
  AudioObjectID dev = 0;
  Get(kAudioObjectSystemObject, kAudioHardwarePropertyDefaultOutputDevice, kAudioObjectPropertyScopeGlobal, &dev);
  if (dev != device_) {
    auto block = (AudioObjectPropertyListenerBlock)listener_;
    if (device_) AudioObjectRemovePropertyListenerBlock(device_, &kDataSource, queue_, block);
    device_ = dev;
    if (device_ && AudioObjectHasProperty(device_, &kDataSource))
      AudioObjectAddPropertyListenerBlock(device_, &kDataSource, queue_, block);
  }
  UInt32 transport = 0, source = 0;
  bool has_source = dev && Get(dev, kAudioDevicePropertyDataSource, kAudioObjectPropertyScopeOutput, &source);
  if (dev) Get(dev, kAudioDevicePropertyTransportType, kAudioObjectPropertyScopeGlobal, &transport);
  ss_output out = SS_OUTPUT_EXTERNAL;
  if (transport == kAudioDeviceTransportTypeBluetooth || transport == kAudioDeviceTransportTypeBluetoothLE)
    out = SS_OUTPUT_HEADPHONES;
  else if (transport == kAudioDeviceTransportTypeBuiltIn) {
    // The jack: data source 'hdpn' (or a device of its own, "External
    // Headphones", on some Macs).
    std::string n = Name(dev);
    for (char& c : n) c = char(std::tolower(static_cast<unsigned char>(c)));
    out = (has_source && source == 'hdpn') || n.find("headphone") != std::string::npos ? SS_OUTPUT_HEADPHONES
                                                                                         : SS_OUTPUT_SPEAKERS;
  }
  int before = current_.exchange(int(out));
  if (log_ && (before != int(out) || !logged_)) {
    logged_ = true;
    log_("output: " + Name(dev) + " (" + FourCC(transport) + (has_source ? ", " + FourCC(source) : "") + "): " +
         ss_output_name(out));
  }
}

}  // namespace ss
