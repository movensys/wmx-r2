// Copyright 2026 Movensys Corporation.
// Licensed under the MIT License. See LICENSE.txt for details.

#ifndef JOINT_POSITION_CONTROLLER_HPP_
#define JOINT_POSITION_CONTROLLER_HPP_

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "lifecycle_msgs/msg/state.hpp"

#include "std_msgs/msg/bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

#include "WMX3Api.h"
#include "CoreMotionApi.h"
#include "CyclicBufferApi.h"

struct StopSegment
{
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> rest;
  double duration;
};

struct StreamLimiter
{
  std::vector<double> refLast;
  std::vector<double> outPos;
  std::vector<double> outVel;

  void reset(const std::vector<double> & position)
  {
    refLast = position;
    outPos = position;
    outVel.assign(position.size(), 0.0);
  }

  StopSegment planStop(bool held, double deceleration)
  {
    refLast = outPos;
    if (held) {
      outVel.assign(outPos.size(), 0.0);
    }

    StopSegment stop{outPos, outVel, outPos, 0.05};
    for (const double v : outVel) {
      stop.duration = std::max(stop.duration, 2.0 * std::fabs(v) / deceleration);
    }
    for (size_t i = 0; i < outPos.size(); ++i) {
      stop.rest[i] += 0.5 * outVel[i] * stop.duration;
    }
    return stop;
  }

  bool settled() const
  {
    for (size_t i = 0; i < outPos.size(); ++i) {
      if (std::fabs(refLast[i] - outPos[i]) > 1e-6 || std::fabs(outVel[i]) > 1e-5) {
        return false;
      }
    }
    return true;
  }

  void limit(
    std::vector<std::vector<double>> & samples, double h,
    const std::vector<double> & maxVelocity, const std::vector<double> & maxAcceleration)
  {
    const double tau = 5.0 * h;
    for (auto & sample : samples) {
      for (size_t i = 0; i < sample.size(); ++i) {
        const double ref = sample[i];
        const double vRef = (ref - refLast[i]) / h;
        const double e = refLast[i] - outPos[i];
        refLast[i] = ref;
        const double a = maxAcceleration[i];
        if (a <= 0.0) {
          const double v = (ref - outPos[i]) / h;
          if (maxVelocity[i] > 0.0 && std::fabs(v) > maxVelocity[i]) {
            outVel[i] = std::copysign(maxVelocity[i], v);
            outPos[i] += outVel[i] * h;
          } else {
            outVel[i] = v;
            outPos[i] = ref;
          }
          sample[i] = outPos[i];
          continue;
        }
        const double corr = std::copysign(
          std::min(std::fabs(e) / tau, std::sqrt(2.0 * a * std::fabs(e))), e);
        double bound = std::sqrt(vRef * vRef + 2.0 * a * std::fabs(e));
        if (maxVelocity[i] > 0.0) {
          bound = std::min(bound, maxVelocity[i]);  // catch-up never exceeds the joint limit
        }
        const double dv = std::clamp(
          std::clamp(vRef + corr, -bound, bound) - outVel[i], -a * h, a * h);
        outVel[i] += dv;
        outPos[i] += outVel[i] * h;
        sample[i] = outPos[i];
      }
    }
  }

  // Limits `samples` and passes them to `send`. A failed send leaves the state unchanged,
  // so that the next samples continue from the last position WMX received.
  template<typename SendT>
  bool limitAndSend(
    std::vector<std::vector<double>> & samples, double h,
    const std::vector<double> & maxVelocity, const std::vector<double> & maxAcceleration,
    SendT && send)
  {
    const StreamLimiter before = *this;
    limit(samples, h, maxVelocity, maxAcceleration);
    if (!send(samples)) {
      *this = before;
      return false;
    }
    return true;
  }
};

inline bool mapJointNames(
  const std::vector<std::string> & names, const std::map<std::string, size_t> & indexByName,
  std::vector<size_t> & indices, std::string & message)
{
  std::vector<bool> filled(names.size(), false);
  indices.assign(names.size(), 0);
  for (size_t j = 0; j < names.size(); ++j) {
    const auto it = indexByName.find(names[j]);
    if (it == indexByName.end() || it->second >= names.size()) {
      message = "joint '" + names[j] + "' is not in joint_name";
      return false;
    }
    if (filled[it->second]) {
      message = "joint '" + names[j] + "' is named more than once";
      return false;
    }
    filled[it->second] = true;
    indices[j] = it->second;
  }
  return true;
}

inline bool expandLimits(
  const std::string & name, size_t axisCount, std::vector<double> & limits,
  std::string & message)
{
  if (limits.size() != 1 && limits.size() != axisCount) {
    message = name + " has " + std::to_string(limits.size()) + " values for " +
      std::to_string(axisCount) + " axes";
    return false;
  }
  for (const double limit : limits) {
    if (!std::isfinite(limit) || limit < 0.0) {
      message = name + " value " + std::to_string(limit) + " must be finite and >= 0";
      return false;
    }
  }
  if (limits.size() == 1) {
    limits.assign(axisCount, limits.front());
  }
  return true;
}

class JointPositionControllerApi
{
public:
  explicit JointPositionControllerApi(const rclcpp::Logger & logger);
  ~JointPositionControllerApi();

  int createDevice(std::string & message);
  void closeDevice();

  int setAxisSelection(const std::vector<int64_t> & axes, std::string & message);
  int getStatus(
    const std::vector<int> & axes, std::vector<double> & posCmd, double & cycleTimeMs,
    std::string & message);

  int openCyclicBuffer(unsigned int numOfCycles, std::string & message);
  int execute(std::string & message);
  int addCommand(
    const std::vector<int> & axes, const std::vector<std::vector<double>> & samples,
    unsigned int intervalCycles, std::string & message);
  int getCyclicBufferStatus(
    const std::vector<int> & axes, unsigned int & remainCount, unsigned int & availableCount,
    wmx3Api::CyclicBufferState::T & state, std::string & message);
  int abort(std::string & message);
  int closeCyclicBuffer(std::string & message);

private:
  rclcpp::Logger logger_;

  const char * deviceName_ = "joint_position_controller";
  unsigned int timeout_ = 10000;

  mutable std::mutex deviceMutex_;

  wmx3Api::AxisSelection axisSel_;
  bool bufferOpen_ = false;

  wmx3Api::WMX3Api wmx3Lib_;
  wmx3Api::CoreMotion cm_;
  wmx3Api::CyclicBuffer cyc_;

  int closeCyclicBufferLocked(std::string & message);
};

class JointPositionController : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  JointPositionController();
  ~JointPositionController() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

private:
  struct JointSample
  {
    std::vector<double> position;
    std::vector<double> velocity;
    std::vector<double> acceleration;
  };

  enum class Interpolation { LINEAR, CUBIC, QUINTIC };

  std::unique_ptr<JointPositionControllerApi> api_;

  std::vector<int64_t> jointAxes_;
  std::vector<std::string> jointNames_;
  std::string jointPositionTopic_;
  int bufferCycles_ = 0;
  int sampleCycles_ = 0;
  double publishPeriod_ = 0.0;
  double leadTime_ = 0.0;
  double streamTimeout_ = 0.0;
  double stopDeceleration_ = 0.0;
  std::vector<double> maxVelocity_;
  std::vector<double> maxAcceleration_;
  std::string interpolationName_;
  Interpolation interpolation_ = Interpolation::CUBIC;

  std::vector<int> axes_;
  std::map<std::string, size_t> indexByName_;
  double cycleTime_ = 0.0;

  std::atomic<bool> inExecution_{false};

  bool streaming_ = false;
  bool draining_ = false;
  JointSample last_;
  StreamLimiter limiter_;
  std::chrono::steady_clock::time_point lastReceived_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr execActiveSub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr jointPositionSub_;
  rclcpp::TimerBase::SharedPtr watchdogTimer_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr streamActivePub_;

  void setRosParameter();
  void publishStreamActive(bool active);

  bool startStream();
  void stopStream(const char * reason);
  bool queueSegment(const JointSample & target, double duration);
  void queueSettle();
  void queueStop();

  bool readPoint(
    const trajectory_msgs::msg::JointTrajectory & traj, size_t index, JointSample & sample);

  void execActiveCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void jointPositionCallback(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg);
  void watchdogCallback();
};

#endif  // JOINT_POSITION_CONTROLLER_HPP_
