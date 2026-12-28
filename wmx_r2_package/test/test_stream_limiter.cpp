// Copyright 2026 Movensys Corporation.
// Licensed under the MIT License. See LICENSE.txt for details.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "joint_position_controller.hpp"

namespace
{
constexpr double kCycle = 0.001;
constexpr double kMaxVelocity = 0.5;
constexpr double kStopDeceleration = 1.0;

struct StopResult
{
  double backlog;
  double distance;
  double peakVelocity;
  bool settled;
};

// Streams a reference faster than max_velocity for one second, then times out and stops
// the way JointPositionController::queueStop() and queueSettle() do.
StopResult stopAfterSaturation(double maxAcceleration, bool held, double direction)
{
  const std::vector<double> maxVel{kMaxVelocity};
  const std::vector<double> maxAcc{maxAcceleration};
  StreamLimiter limiter;
  limiter.reset({0.0});

  for (int k = 1; k <= 1000; ++k) {
    std::vector<std::vector<double>> samples{{direction * 1.0 * k * kCycle}};
    limiter.limit(samples, kCycle, maxVel, maxAcc);
  }

  StopResult result{};
  result.backlog = std::fabs(limiter.refLast[0] - limiter.outPos[0]);

  const double start = limiter.outPos[0];
  const StopSegment stop = limiter.planStop(held, kStopDeceleration);
  const double p0 = stop.position[0];
  const double v0 = stop.velocity[0];
  const double T = stop.duration;
  const double d = stop.rest[0] - p0;

  const int count = static_cast<int>(std::round(T / kCycle));
  for (int k = 1; k <= count + 2000; ++k) {
    const double s = std::min(1.0, static_cast<double>(k) / count);
    const double ref =
      p0 + s * (v0 * T + s * ((3.0 * d - 2.0 * v0 * T) + s * (-2.0 * d + v0 * T)));
    std::vector<std::vector<double>> samples{{ref}};
    limiter.limit(samples, kCycle, maxVel, maxAcc);
    result.distance = std::max(result.distance, std::fabs(samples[0][0] - start));
    result.peakVelocity = std::max(result.peakVelocity, std::fabs(limiter.outVel[0]));
  }
  result.settled = limiter.settled();
  return result;
}
}  // namespace

TEST(StreamLimiter, StopsShortlyAfterSustainedSaturation)
{
  // v^2 / stop_deceleration, plus 5 % for the limiter's lag.
  const double allowed = 1.05 * kMaxVelocity * kMaxVelocity / kStopDeceleration;
  for (const double maxAcceleration : {0.0, 1.0}) {
    for (const double direction : {1.0, -1.0}) {
      const StopResult r = stopAfterSaturation(maxAcceleration, false, direction);
      EXPECT_GT(r.backlog, 0.45) << "max_acceleration " << maxAcceleration;
      EXPECT_LE(r.distance, allowed) << "max_acceleration " << maxAcceleration;
      EXPECT_LE(r.peakVelocity, kMaxVelocity + 1e-9) << "max_acceleration " << maxAcceleration;
      EXPECT_TRUE(r.settled) << "max_acceleration " << maxAcceleration;
    }
  }
}

TEST(StreamLimiter, RetryAfterFailedSendContinuesFromLastSentPosition)
{
  for (const double maxAcceleration : {0.0, 1.0}) {
    const std::vector<double> maxVel{kMaxVelocity};
    const std::vector<double> maxAcc{maxAcceleration};
    StreamLimiter limiter;
    limiter.reset({0.0});

    double lastSent = 0.0;
    double largestStep = 0.0;
    bool fail = false;
    const auto send = [&](const std::vector<std::vector<double>> & samples) {
        if (fail) {
          return false;
        }
        for (const auto & sample : samples) {
          largestStep = std::max(largestStep, std::fabs(sample[0] - lastSent));
          lastSent = sample[0];
        }
        return true;
      };
    const auto settle = [&]() {
        std::vector<std::vector<double>> samples(50, std::vector<double>{1.0});
        return limiter.limitAndSend(samples, kCycle, maxVel, maxAcc, send);
      };

    ASSERT_TRUE(settle());
    const StreamLimiter before = limiter;

    fail = true;
    for (int i = 0; i < 100; ++i) {
      EXPECT_FALSE(settle());
    }
    EXPECT_EQ(limiter.refLast, before.refLast);
    EXPECT_EQ(limiter.outPos, before.outPos);
    EXPECT_EQ(limiter.outVel, before.outVel);
    EXPECT_FALSE(limiter.settled());

    fail = false;
    for (int i = 0; i < 100; ++i) {
      ASSERT_TRUE(settle());
    }
    EXPECT_LE(largestStep, kMaxVelocity * kCycle + 1e-9) << "max_acceleration " << maxAcceleration;
    EXPECT_NEAR(lastSent, 1.0, 1e-6);
    EXPECT_TRUE(limiter.settled());
  }
}

TEST(StreamLimiter, DoesNotMoveAgainOnceTheQueueRanEmpty)
{
  for (const double maxAcceleration : {0.0, 1.0}) {
    const StopResult r = stopAfterSaturation(maxAcceleration, true, 1.0);
    EXPECT_GT(r.backlog, 0.45) << "max_acceleration " << maxAcceleration;
    EXPECT_NEAR(r.distance, 0.0, 1e-9) << "max_acceleration " << maxAcceleration;
    EXPECT_TRUE(r.settled) << "max_acceleration " << maxAcceleration;
  }
}
