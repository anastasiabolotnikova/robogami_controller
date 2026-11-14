#include "RobogamiController.h"

#include <mc_rbdyn/GripperSurface.h>
#include <mc_solver/TasksQPSolver.h>

#include <RBDyn/FD.h>

RobogamiController::RobogamiController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config)
{
  // The main robot's module can only be chosen in the global mc_rtc configuration
  std::string expected = config("expectedModule", std::string{"robogami_big"});
  if(!expected.empty() && rm->name != expected)
  {
    mc_rtc::log::warning("RobogamiController: main robot module is \"{}\", expected \"{}\" -- set MainRobot: {{module: {}}} "
                         "in your global mc_rtc.yaml",
                         rm->name, expected, expected);
  }
  setupDynamics(config("dynamics", mc_rtc::Configuration{}));
  mc_rtc::log::success("RobogamiController init done ({})", rm->name);
}

void RobogamiController::setupDynamics(const mc_rtc::Configuration & config)
{
  auto & robot = this->robot();
  auto damper = config("damper", std::array<double, 3>{0.1, 0.01, 0.5});
  double velocityPercent = config("velocityPercent", 0.5);
  if(!config("enabled", true))
  {
    // Joint position and velocity limits only
    mc_rtc::log::warning("RobogamiController: dynamics constraint disabled, torque limits are not enforced");
    kinematicsConstraint_ = std::make_shared<mc_solver::KinematicsConstraint>(robots(), robot.robotIndex(), solver().dt(),
                                                                              damper, velocityPercent);
    solver().addConstraintSet(*kinematicsConstraint_);
    return;
  }
  motors_ = config("motors", std::vector<std::string>{"l1", "l2", "l3"});
  stallTorqueFraction_ = config("stallTorqueFraction", 0.5);
  double passiveTorque = config("passiveTorqueLimit", 0.0);
  if(stallTorqueFraction_ <= 0.0 || stallTorqueFraction_ > 1.0)
  {
    mc_rtc::log::error_and_throw("RobogamiController: dynamics/stallTorqueFraction must be in (0, 1], got {}",
                                 stallTorqueFraction_);
  }

  // The structural contacts (closed leg chains, base mounting, module stacking) are rigid in the model, but the
  // description's single-point planar surfaces can only push. Replace them by gripper surfaces (bilateral contacts):
  // three points around the surface origin, each with two opposite cones, which transmit a full wrench. Done here
  // and not in the description, because the extra contact points make the QP several times slower.
  double radius = config("rigidSurfaceRadius", 0.01);
  for(const auto & name : config("rigidSurfaces", std::vector<std::string>{"Base", "Top", "Leg2", "Leg3", "TopLeg2",
                                                                           "TopLeg3"}))
  {
    if(!robot.hasSurface(name))
    {
      mc_rtc::log::warning("RobogamiController: no surface {} to make rigid", name);
      continue;
    }
    const auto & old = robot.surface(name);
    std::vector<sva::PTransformd> points;
    // Equilateral triangle on a circle of the given radius: the shortest lever arm is radius / 2
    for(double a : {mc_rtc::constants::PI / 2.0, mc_rtc::constants::PI * 7.0 / 6.0, mc_rtc::constants::PI * 11.0 / 6.0})
    {
      Eigen::Vector3d p(radius * std::cos(a), radius * std::sin(a), 0.0);
      points.emplace_back(Eigen::Matrix3d::Identity(), p);
      points.emplace_back(sva::RotX(mc_rtc::constants::PI), p);
    }
    robot.addSurface(std::make_shared<mc_rbdyn::GripperSurface>(name, old.bodyName(), old.X_b_s(), old.materialName(),
                                                                points, sva::PTransformd::Identity(), 0.0),
                     false);
  }

  // Torque bounds as read from the URDF; the floating base keeps its zero bounds
  auto & tl = robot.tl();
  auto & tu = robot.tu();
  std::vector<bool> isMotor(robot.mb().nrJoints(), false);
  for(const auto & m : motors_)
  {
    auto i = robot.jointIndexByName(m);
    isMotor[i] = true;
    double stall = tu[i][0];
    stallTorque_.push_back(stall);
    tl[i][0] = -stallTorqueFraction_ * stall;
    tu[i][0] = stallTorqueFraction_ * stall;
    mc_rtc::log::info("RobogamiController: {} torque limited to {:.3f} Nm ({:.0f}% of {:.2f} Nm stall)", m, tu[i][0],
                      stallTorqueFraction_ * 100.0, stall);
  }
  // Passive joints are not actuated: the load goes through the closed leg chains (contacts)
  for(int i = 1; i < robot.mb().nrJoints(); ++i)
  {
    if(isMotor[i] || robot.mb().joint(i).dof() == 0) { continue; }
    for(size_t k = 0; k < tl[i].size(); ++k)
    {
      tl[i][k] = -passiveTorque;
      tu[i][k] = passiveTorque;
    }
  }

  // Replaces the kinematics constraint (it also enforces the joint position and velocity limits)
  dynamicsConstraint_ = std::make_shared<mc_solver::DynamicsConstraint>(robots(), robot.robotIndex(), solver().dt(),
                                                                        damper, velocityPercent);
  solver().addConstraintSet(*dynamicsConstraint_);

  // Motor torques and their share of stall torque
  motorTorque_.resize(motors_.size(), 0.0);
  for(size_t k = 0; k < motors_.size(); ++k)
  {
    auto i = robot.jointIndexByName(motors_[k]);
    logger().addLogEntry("torque_" + motors_[k], [this, i]() { return this->robot().mbc().jointTorque[i][0]; });
    logger().addLogEntry("torqueStallRatio_" + motors_[k],
                         [this, i, k]() { return std::abs(this->robot().mbc().jointTorque[i][0]) / stallTorque_[k]; });
  }
  // Diagnostics of the dynamics constraint. mc_rtc's jointTorque is H qdd + C - J^T (generators lambda) from the
  // solver's own result, so its floating-base part is the residual of the base's force balance (should be zero).
  logger().addLogEntry("dyn_ffResidual",
                       [this]()
                       {
                         const auto & t = this->robot().mbc().jointTorque[0];
                         Eigen::Vector6d r = Eigen::Vector6d::Zero();
                         for(size_t k = 0; k < t.size() && k < 6; ++k) { r(static_cast<Eigen::Index>(k)) = t[k]; }
                         return r;
                       });
  logger().addLogEntry("dyn_jointTorque0_size", [this]() { return static_cast<double>(this->robot().mbc().jointTorque[0].size()); });
  logger().addLogEntry("dyn_motionConstrTorque_ff",
                       [this]() { return Eigen::Vector6d(dynamicsConstraint_->motionConstr().torque().head<6>()); });
  // Gravity and velocity terms on the floating base, computed independently with RBDyn (C = Coriolis + gravity)
  logger().addLogEntry("dyn_rbdynC_ff",
                       [this]()
                       {
                         rbd::ForwardDynamics fd(this->robot().mb());
                         fd.computeC(this->robot().mb(), this->robot().mbc());
                         return Eigen::Vector6d(fd.C().head<6>());
                       });
  logger().addLogEntry("dyn_solverAlphaD_ff",
                       [this]()
                       {
                         Eigen::VectorXd a = mc_solver::tasks_solver(solver()).solver().alphaDVec(
                             static_cast<int>(this->robot().robotIndex()));
                         return Eigen::Vector6d(a.head<6>());
                       });

  // Per contact: net world-frame force on this robot, rebuilt from the solver's lambda on both sides (r1 and, for
  // self-contacts, r2). Self-contacts should give zero; their sum with the ground contact should equal the weight.
  for(size_t c = 0; c < 3; ++c)
  {
    logger().addLogEntry("dyn_contactNetForce_" + std::to_string(c),
                         [this, c]()
                         {
                           auto & ts = mc_solver::tasks_solver(solver());
                           const auto & contacts = ts.solver().data().allContacts();
                           if(c >= contacts.size()) { return Eigen::Vector3d::Zero().eval(); }
                           const auto & bc = contacts[c];
                           Eigen::VectorXd lambda = ts.lambdaVec(static_cast<int>(c));
                           Eigen::Vector3d f = Eigen::Vector3d::Zero();
                           auto side = [&](int rIndex, const std::string & body, const std::vector<Eigen::Vector3d> & pts,
                                           const std::vector<tasks::qp::FrictionCone> & cones)
                           {
                             if(rIndex != static_cast<int>(this->robot().robotIndex())) { return; }
                             const auto & X_0_b = this->robot().mbc().bodyPosW[this->robot().bodyIndexByName(body)];
                             f += X_0_b.rotation().transpose() * bc.force(lambda, pts, cones).force();
                           };
                           side(bc.contactId.r1Index, bc.contactId.r1BodyName, bc.r1Points, bc.r1Cones);
                           side(bc.contactId.r2Index, bc.contactId.r2BodyName, bc.r2Points, bc.r2Cones);
                           return f;
                         });
  }
  // Inside the solver: the motion constraint's lambda columns (floating-base rows) times each contact's lambda.
  // -(sum) should equal RBDyn's C on the floating base; per contact it is the wrench the solver actually uses.
  for(size_t c = 0; c < 3; ++c)
  {
    logger().addLogEntry("dyn_solverContactWrench_ff_" + std::to_string(c),
                         [this, c]()
                         {
                           auto & ts = mc_solver::tasks_solver(solver());
                           const auto & data = ts.solver().data();
                           if(c >= data.allContacts().size()) { return Eigen::Vector6d::Zero().eval(); }
                           const auto & A = dynamicsConstraint_->motionConstr().AGenInEq();
                           Eigen::VectorXd lambda = ts.lambdaVec(static_cast<int>(c));
                           return Eigen::Vector6d(-A.block(0, data.lambdaBegin(static_cast<int>(c)), 6, lambda.size()) * lambda);
                         });
  }
  logger().addLogEntry("dyn_contactNames",
                       [this]()
                       {
                         std::string n;
                         for(const auto & bc : mc_solver::tasks_solver(solver()).solver().data().allContacts())
                         {
                           n += bc.contactId.r1BodyName + "/" + bc.contactId.r2BodyName + ";";
                         }
                         return n;
                       });

  // Largest torque on a passive joint (should stay negligible: they are not actuated)
  std::vector<int> passive;
  for(int i = 1; i < robot.mb().nrJoints(); ++i)
  {
    if(!isMotor[i] && robot.mb().joint(i).dof() == 1) { passive.push_back(i); }
  }
  logger().addLogEntry("torque_passiveMaxAbs",
                       [this, passive]()
                       {
                         double m = 0.0;
                         for(int i : passive) { m = std::max(m, std::abs(this->robot().mbc().jointTorque[i][0])); }
                         return m;
                       });
  gui()->addElement({"Robogami", "Torque"},
                    mc_rtc::gui::Label("Limit [% of stall]", [this]() { return std::to_string(stallTorqueFraction_ * 100.0); }),
                    mc_rtc::gui::ArrayLabel("Motor torque [% of stall]", {"l1", "l2", "l3"},
                                            [this]()
                                            {
                                              std::vector<double> r;
                                              for(size_t k = 0; k < motors_.size(); ++k)
                                              {
                                                auto i = this->robot().jointIndexByName(motors_[k]);
                                                r.push_back(100.0 * std::abs(this->robot().mbc().jointTorque[i][0])
                                                            / stallTorque_[k]);
                                              }
                                              return r;
                                            }));
}

bool RobogamiController::run()
{
  return mc_control::fsm::Controller::run();
}

void RobogamiController::reset(const mc_control::ControllerResetData & reset_data)
{
  mc_control::fsm::Controller::reset(reset_data);

  // Low joint weights in posture task for passive DoFs
  std::map<std::string, double> jointWeights = {{"x_l1rotx", 0.001},
                                                {"x_l1roty", 0.001},
                                                {"x_l1top", 0.001},
                                                {"x_l2rotx", 0.001},
                                                {"x_l2roty", 0.001},
                                                {"x_l2top", 0.001},
                                                {"x_l3rotx", 0.001},
                                                {"x_l3roty", 0.001},
                                                {"x_l3top", 0.001},
                                                {"l1topBase", 0.001},
                                                {"l2TopMove", 0.001},
                                                {"l3TopMove", 0.001}};
                                              
  getPostureTask("robogami_1")->jointWeights(jointWeights);

}


