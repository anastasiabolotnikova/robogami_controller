#pragma once

#include <mc_control/mc_controller.h>
#include <mc_control/fsm/Controller.h>
#include <mc_solver/DynamicsConstraint.h>
#include <mc_solver/KinematicsConstraint.h>

#include "api.h"

struct RobogamiController_DLLAPI RobogamiController : public mc_control::fsm::Controller
{
  RobogamiController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

private:
  /** Torque limits: motors at stallTorqueFraction of their URDF effort (taken as stall torque), passive joints
   * unactuated; enforced by a dynamics constraint (also joint position and velocity limits) */
  void setupDynamics(const mc_rtc::Configuration & config);

  std::shared_ptr<mc_solver::DynamicsConstraint> dynamicsConstraint_;
  std::shared_ptr<mc_solver::KinematicsConstraint> kinematicsConstraint_; // when dynamics is disabled
  std::vector<std::string> motors_;
  std::vector<double> stallTorque_;
  double stallTorqueFraction_ = 0.5;
  std::vector<double> motorTorque_; // logged
};