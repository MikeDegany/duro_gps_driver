#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <random>

#include "duro_gps_driver/device_clock.hpp"

using duro_gps_driver::DeviceClock;

namespace
{
constexpr int64_t MS = 1000000LL;
constexpr int64_t SEC = 1000 * MS;
constexpr int64_t HOST_START = 1800000000LL * SEC;
constexpr int64_t PERIOD = 10047000LL;  // Duro IMU, 99.5 Hz

// Half of the messages arrive quickly, the rest up to 28 ms late, as measured on a Duro over Ethernet.
struct Link
{
  std::mt19937 rng{42};
  int64_t delay()
  {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    return static_cast<int64_t>((u(rng) < 0.5 ? 0.3 + 0.1 * u(rng) : 0.3 + 27.7 * u(rng)) * MS);
  }
};
}  // namespace

TEST(DeviceClock, RemovesTransportJitterAndFollowsDrift)
{
  for (double ppm : {-100.0, 0.0, 100.0})
  {
    DeviceClock clock;
    Link link;
    int64_t worst = 0, last = 0;
    for (int64_t i = 0; i < 60000; ++i)  // 10 minutes
    {
      const int64_t device = i * PERIOD;
      const int64_t truth = HOST_START + device + static_cast<int64_t>(device * ppm * 1e-6);
      const int64_t arrival = truth + link.delay();
      const int64_t stamp = clock.toHost(device, arrival);
      EXPECT_LE(stamp, arrival);
      EXPECT_GT(stamp, last);
      last = stamp;
      if (i > 500) worst = std::max<int64_t>(worst, std::llabs(stamp - truth));
    }
    EXPECT_LT(worst, 1 * MS) << ppm << " ppm";
  }
}

TEST(DeviceClock, RestartsWhenDeviceReboots)
{
  DeviceClock clock;
  int64_t host = HOST_START;
  for (int64_t i = 0; i < 1000; ++i) clock.toHost(5000 * SEC + i * PERIOD, host += PERIOD);
  host += 30 * SEC;
  for (int64_t i = 0; i < 1000; ++i)
  {
    host += PERIOD;
    EXPECT_EQ(clock.toHost(2 * SEC + i * PERIOD, host), host);
  }
}

TEST(DeviceClock, RecoversFromHostClockSteps)
{
  for (int64_t step : {-2 * SEC, 2 * SEC})
  {
    DeviceClock clock;
    int64_t stamp = 0, host = 0;
    for (int64_t i = 0; i < 2000; ++i)
    {
      host = HOST_START + i * PERIOD + (i >= 1000 ? step : 0);
      stamp = clock.toHost(i * PERIOD, host);
      EXPECT_LE(stamp, host);
    }
    EXPECT_EQ(stamp, host);
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
