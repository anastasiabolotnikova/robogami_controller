#include "RobogamiWorkspaceSweep.h"

#include <mc_control/fsm/Controller.h>
#include <mc_rbdyn/rpy_utils.h>

#include <algorithm>
#include <cmath>
#include <filesystem>

void RobogamiWorkspaceSweep::configure(const mc_rtc::Configuration & config)
{
  config("robot", robot_);
  config("frame", frame_);
  config("tiltAxis", tiltAxis_);
  config("motors", motors_);
  config("grid", grid_);
  config("margin", margin_);
  config("tolerance", tolerance_);
  config("settleSpeed", settleSpeed_);
  config("minDuration", minDuration_);
  config("timeout", timeout_);
  config("stiffness", stiffness_);
  config("weight", weight_);
  config("outputFile", outputFile_);
}

void RobogamiWorkspaceSweep::start(mc_control::fsm::Controller & ctl)
{
  if(robot_.empty()) { robot_ = ctl.robot().name(); }
  auto & robot = ctl.robot(robot_);
  if(motors_.size() != 3 || grid_ < 2)
  {
    mc_rtc::log::error_and_throw("[{}] needs 3 motors and a grid of at least 2 points", name());
  }

  // Grid over each motor's range, serpentine order so that consecutive targets are neighbours
  std::array<std::vector<double>, 3> axes;
  for(size_t k = 0; k < 3; ++k)
  {
    motorIndex_[k] = robot.jointIndexByName(motors_[k]);
    double lo = robot.ql()[motorIndex_[k]][0] + margin_;
    double hi = robot.qu()[motorIndex_[k]][0] - margin_;
    for(int i = 0; i < grid_; ++i) { axes[k].push_back(lo + (hi - lo) * i / (grid_ - 1)); }
  }
  for(int i = 0; i < grid_; ++i)
  {
    for(int jj = 0; jj < grid_; ++jj)
    {
      int j = (i % 2 == 0) ? jj : grid_ - 1 - jj;
      for(int kk = 0; kk < grid_; ++kk)
      {
        int k = ((i * grid_ + jj) % 2 == 0) ? kk : grid_ - 1 - kk;
        targets_.push_back({axes[0][i], axes[1][j], axes[2][k]});
      }
    }
  }

  posture_ = ctl.getPostureTask(robot_);
  stiffness0_ = posture_->stiffness();
  weight0_ = posture_->weight();
  posture_->stiffness(stiffness_);
  posture_->weight(weight_);

  // Don't overwrite earlier sweeps
  namespace fs = std::filesystem;
  fs::path out(outputFile_);
  for(int i = 2; fs::exists(out); ++i)
  {
    out = fs::path(outputFile_).replace_filename(fs::path(outputFile_).stem().string() + "_" + std::to_string(i)
                                                 + fs::path(outputFile_).extension().string());
  }
  outputFile_ = out.string();
  csv_.open(outputFile_);
  if(!csv_) { mc_rtc::log::error("[{}] cannot write {}, results only in the log", name(), outputFile_); }
  csv_ << "index,target_" << motors_[0] << ",target_" << motors_[1] << ",target_" << motors_[2] << ",q_" << motors_[0]
       << ",q_" << motors_[1] << ",q_" << motors_[2] << ",reached,max_error,time,x,y,z,roll,pitch,yaw,tilt\n";

  ctl.logger().addLogEntry(name() + "_index", [this]() { return static_cast<double>(current_); });
  ctl.logger().addLogEntry(name() + "_target", [this]() -> const Eigen::Vector3d & { return target_; });
  ctl.logger().addLogEntry(name() + "_q", [this]() -> const Eigen::Vector3d & { return q_; });
  ctl.logger().addLogEntry(name() + "_error", [this]() { return error_; });
  ctl.logger().addLogEntry(name() + "_X_base_" + frame_, [this]() -> const sva::PTransformd & { return X_base_frame_; });

  mc_rtc::log::info("[{}] {} targets ({}^3), results to {}", name(), targets_.size(), grid_, outputFile_);
  current_ = 0;
  setTarget(ctl);
}

void RobogamiWorkspaceSweep::setTarget(mc_control::fsm::Controller & ctl)
{
  const auto & t = targets_[current_];
  target_ = Eigen::Vector3d(t[0], t[1], t[2]);
  posture_->target({{motors_[0], {t[0]}}, {motors_[1], {t[1]}}, {motors_[2], {t[2]}}});
  t_ = 0.0;
}

bool RobogamiWorkspaceSweep::run(mc_control::fsm::Controller & ctl)
{
  if(current_ >= targets_.size()) { return true; }
  auto & robot = ctl.robot(robot_);
  t_ += ctl.timeStep;

  double speed = 0.0;
  error_ = 0.0;
  for(size_t k = 0; k < 3; ++k)
  {
    q_[static_cast<Eigen::Index>(k)] = robot.mbc().q[motorIndex_[k]][0];
    speed = std::max(speed, std::abs(robot.mbc().alpha[motorIndex_[k]][0]));
    error_ = std::max(error_, std::abs(q_[static_cast<Eigen::Index>(k)] - target_[static_cast<Eigen::Index>(k)]));
  }
  X_base_frame_ = robot.frame(frame_).position() * robot.posW().inv();

  bool reached = error_ < tolerance_;
  bool settled = t_ >= minDuration_ && speed < settleSpeed_;
  if((reached && settled) || (settled && t_ > 1.0) || t_ >= timeout_)
  {
    if(reached) { ++nReached_; }
    Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(X_base_frame_.rotation());
    // sva rotations are base-to-frame: the frame's axis in the base is E^T a
    Eigen::Vector3d axis = X_base_frame_.rotation().transpose() * tiltAxis_.normalized();
    double tilt = std::acos(std::clamp(axis.z(), -1.0, 1.0));
    const auto & p = X_base_frame_.translation();
    csv_ << current_ << "," << target_[0] << "," << target_[1] << "," << target_[2] << "," << q_[0] << "," << q_[1]
         << "," << q_[2] << "," << reached << "," << error_ << "," << t_ << "," << p.x() << "," << p.y() << "," << p.z()
         << "," << rpy.x() << "," << rpy.y() << "," << rpy.z() << "," << tilt << "\n";
    if(++current_ >= targets_.size())
    {
      output("OK");
      return true;
    }
    setTarget(ctl);
  }
  return false;
}

void RobogamiWorkspaceSweep::teardown(mc_control::fsm::Controller & ctl)
{
  csv_.close();
  posture_->stiffness(stiffness0_);
  posture_->weight(weight0_);
  for(const auto & e : {"_index", "_target", "_q", "_error"}) { ctl.logger().removeLogEntry(name() + e); }
  ctl.logger().removeLogEntry(name() + "_X_base_" + frame_);
  mc_rtc::log::info("[{}] {} of {} targets reached within {} rad; written to {}", name(), nReached_, current_,
                    tolerance_, outputFile_);
}

EXPORT_SINGLE_STATE("RobogamiWorkspaceSweep", RobogamiWorkspaceSweep)
