#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/PostureTask.h>

#include <array>
#include <fstream>
#include <string>
#include <vector>

/** Workspace analysis: drives the motor joints (l1, l2, l3) through a grid of targets spanning their range, one after
 * the other, and records for each the configuration the controller actually reaches -- with all of its constraints
 * (closed leg chains, joint limits, the module's distance limits) -- and the end-effector pose in the base frame.
 * Results go to the log (WorkspaceSweep_*) and to a CSV file, one row per grid point.
 */
struct RobogamiWorkspaceSweep : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  // Configuration
  std::string robot_; // default: main robot
  std::string frame_ = "endEffector";
  /** Axis of frame along the module (endEffector: x); tilt = its angle from the base z axis */
  Eigen::Vector3d tiltAxis_ = Eigen::Vector3d::UnitX();
  std::vector<std::string> motors_ = {"l1", "l2", "l3"};
  /** Grid points per motor */
  int grid_ = 5;
  /** Kept away from the motor joint limits [rad]: the kinematics constraint keeps joints 0.01 rad from their limits */
  double margin_ = 0.02;
  /** A point is recorded once every motor is within tolerance of its target and the robot has settled, or after
   * timeout; reached = within tolerance */
  double tolerance_ = 0.02; // rad
  double settleSpeed_ = 0.02; // rad/s
  double minDuration_ = 0.2; // s
  double timeout_ = 3.0; // s
  double stiffness_ = 10.0;
  double weight_ = 10.0;
  /** Results file; an existing file is not overwritten: _2, _3, ... is added to the name */
  std::string outputFile_ = "/tmp/robogami_workspace.csv";

  // State
  std::shared_ptr<mc_tasks::PostureTask> posture_;
  double stiffness0_ = 0.0, weight0_ = 0.0;
  std::vector<std::array<double, 3>> targets_;
  std::array<size_t, 3> motorIndex_;
  size_t current_ = 0;
  double t_ = 0.0;
  size_t nReached_ = 0;
  std::ofstream csv_;

  // Logged
  Eigen::Vector3d target_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d q_ = Eigen::Vector3d::Zero();
  sva::PTransformd X_base_frame_ = sva::PTransformd::Identity();
  double error_ = 0.0;

  void setTarget(mc_control::fsm::Controller & ctl);
};
