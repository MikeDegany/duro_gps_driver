#ifndef DURO_GPS_DRIVER__DEVICE_CLOCK_HPP_
#define DURO_GPS_DRIVER__DEVICE_CLOCK_HPP_

#include <algorithm>
#include <cstdint>
#include <limits>

namespace duro_gps_driver
{

/**
 * Converts the time at which the device measured something into host time.
 *
 * The two clocks start at different moments and run at slightly different speeds, and every message reaches
 * the host after an unknown, varying delay. A message can never arrive before it was measured, so the smallest
 * (arrival - device time) seen recently is the best estimate of the offset between the clocks.
 * See E. Olson, "A Passive Solution to the Sensor Synchronization Problem", IROS 2010.
 *
 * Only the last few seconds are used, so the estimate follows clock drift and recovers from host clock steps.
 * What remains is a constant error equal to the shortest transport delay.
 */
class DeviceClock
{
public:
  explicit DeviceClock(int64_t window_ns = 4000000000LL) : half_window_ns_(window_ns / 2) {}

  /// All times in nanoseconds. The result is never later than arrival_ns.
  int64_t toHost(int64_t device_ns, int64_t arrival_ns)
  {
    // Device reboot, counter wrap-around, new GPS week or a long silence: start again.
    if (!running_ || device_ns < last_device_ns_ || device_ns - last_device_ns_ > 2 * half_window_ns_)
    {
      previous_min_ns_ = current_min_ns_ = NONE;
      half_start_ns_ = device_ns;
      running_ = false;
    }
    else if (device_ns - half_start_ns_ >= half_window_ns_)
    {
      previous_min_ns_ = current_min_ns_;
      current_min_ns_ = NONE;
      half_start_ns_ = device_ns;
    }
    current_min_ns_ = std::min(current_min_ns_, arrival_ns - device_ns);

    int64_t host_ns = device_ns + offset();
    // While the estimate settles it can drop by more than one sample period; keep the output increasing.
    if (running_ && device_ns > last_device_ns_ && host_ns <= last_host_ns_ && last_host_ns_ < arrival_ns &&
        last_host_ns_ - host_ns < MAX_HOLD_NS)
    {
      host_ns = last_host_ns_ + 1;
    }
    running_ = true;
    last_device_ns_ = device_ns;
    last_host_ns_ = host_ns;
    return host_ns;
  }

  /// Current estimate of host time minus device time, including the shortest transport delay.
  int64_t offset() const { return std::min(previous_min_ns_, current_min_ns_); }

private:
  static constexpr int64_t NONE = std::numeric_limits<int64_t>::max();
  static constexpr int64_t MAX_HOLD_NS = 100000000LL;

  const int64_t half_window_ns_;
  int64_t previous_min_ns_ = NONE, current_min_ns_ = NONE;
  int64_t half_start_ns_ = 0, last_device_ns_ = 0, last_host_ns_ = 0;
  bool running_ = false;
};

}  // namespace duro_gps_driver

#endif  // DURO_GPS_DRIVER__DEVICE_CLOCK_HPP_
