// Copyright 2026 Movensys Corporation.
// Licensed under the MIT License. See LICENSE.txt for details.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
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
// the way JointPositionController::queueStop() and feedStop() do.
StopResult stopAfterSaturation(double maxAcceleration, double direction)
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
  const StopSegment stop = limiter.planStop(kStopDeceleration);
  for (size_t sent = 0; sent < 4000; sent += 50) {
    auto samples = stop.sample(sent, 50, kCycle);
    limiter.limit(samples, kCycle, maxVel, maxAcc);
    for (const auto & sample : samples) {
      result.distance = std::max(result.distance, std::fabs(sample[0] - start));
    }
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
      const StopResult r = stopAfterSaturation(maxAcceleration, direction);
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

// 2 rad/s at 1 rad/s^2 takes 4 s, more than the buffer holds. Input resumes, in the
// opposite direction, while the arm is still stopping.
TEST(StreamLimiter, ResumingDuringLongStopRespondsAtOnce)
{
  constexpr size_t kBufferSize = 2048;
  constexpr double kAcceleration = 2.0;
  const std::vector<double> maxVel{2.0};
  const std::vector<double> maxAcc{kAcceleration};

  for (const int resumeAt : {1, 500, 3000, 100000}) {
    StreamLimiter limiter;
    limiter.reset({0.0});
    limiter.outVel = {2.0};
    std::deque<double> queue;
    for (int k = 1; k <= 25; ++k) {
      queue.push_back(2.0 * k * kCycle);
    }
    limiter.outPos = {queue.back()};

    const auto send = [&](const std::vector<std::vector<double>> & samples) {
        for (const auto & sample : samples) {
          queue.push_back(sample[0]);
        }
        return true;
      };

    const StopSegment stop = limiter.planStop(1.0);
    EXPECT_DOUBLE_EQ(stop.duration, 4.0);
    size_t sent = 0;
    double position = 0.0;
    double velocity = 2.0;
    const auto execute = [&]() {
        const double v = (queue.front() - position) / kCycle;
        EXPECT_LE(std::fabs(v - velocity), kAcceleration * kCycle + 1e-6);
        position = queue.front();
        velocity = v;
        queue.pop_front();
      };

    int cycle = 0;
    for (; cycle < resumeAt && !queue.empty(); ++cycle) {
      if (cycle % 10 == 0 &&
        (static_cast<double>(sent) * kCycle < stop.duration || !limiter.settled()))
      {
        const size_t count =
          StopSegment::pieceSize(queue.size(), kBufferSize - queue.size(), kCycle);
        auto samples = stop.sample(sent, count, kCycle);
        ASSERT_TRUE(limiter.limitAndSend(samples, kCycle, maxVel, maxAcc, send));
        sent += count;
      }
      ASSERT_LE(queue.size(), 150u);
      execute();
    }

    if (queue.empty()) {
      EXPECT_GE(cycle, 4000);
      EXPECT_TRUE(limiter.settled());
      EXPECT_NEAR(position, 0.05 + 4.0, 0.05);
      continue;
    }

    // Everything still queued is executed before the first resumed command.
    EXPECT_LE(queue.size(), 150u) << "resumed after " << resumeAt << " ms";
    limiter.dropLag();
    const double from = limiter.outPos[0];
    const double speedAtResume = limiter.outVel[0];
    const size_t staleCommands = queue.size();
    std::vector<std::vector<double>> samples;
    for (int k = 1; k <= 10000; ++k) {
      samples.push_back({from - 0.5 * k * kCycle});
    }
    ASSERT_TRUE(limiter.limitAndSend(samples, kCycle, maxVel, maxAcc, send));
    for (size_t k = 0; k < staleCommands + 100; ++k) {
      execute();
    }
    EXPECT_NEAR(velocity, speedAtResume - 0.1 * kAcceleration, 0.02)
      << "no full braking within 0.1 s of the first resumed command";
    while (!queue.empty()) {
      execute();
    }
    EXPECT_NEAR(velocity, -0.5, 0.05);
  }
}

TEST(StreamLimiter, StopPieceNeverExceedsFreeSpace)
{
  EXPECT_EQ(StopSegment::pieceSize(0, 4096, kCycle), 50u);
  EXPECT_EQ(StopSegment::pieceSize(99, 4096, kCycle), 50u);
  EXPECT_EQ(StopSegment::pieceSize(100, 4096, kCycle), 0u);
  EXPECT_EQ(StopSegment::pieceSize(44, 20, kCycle), 20u);
}
