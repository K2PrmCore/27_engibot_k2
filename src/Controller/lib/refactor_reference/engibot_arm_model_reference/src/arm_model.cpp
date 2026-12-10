#include "engibot_arm_model_reference/arm_model.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include <Eigen/Cholesky>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <yaml-cpp/yaml.h>

namespace engibot_arm_model_reference
{
struct ArmModel::ModelData
{
  pinocchio::Model model;
  std::unique_ptr<pinocchio::Data> data;
  pinocchio::FrameIndex tip{};
};

ArmModel::ArmModel() = default;
ArmModel::~ArmModel() = default;

bool ArmModel::configure(const std::string & urdf, const std::string & inertias,
  const std::array<std::string, 6> & joint_names, std::string & error)
{
  model_.reset();
  auto candidate = std::make_unique<ModelData>();
  auto & model = candidate->model;
  try {
    auto yaml = YAML::LoadFile(inertias);
    if (!yaml["parameter_frame"] || yaml["parameter_frame"].as<std::string>() != "urdf_link") {
      throw std::runtime_error("Inertial parameters must use the URDF link frame");
    }
    pinocchio::urdf::buildModel(urdf, model);
    if (model.nq != 6 || model.nv != 6 || !model.existFrame("link_6", pinocchio::BODY)) {
      throw std::runtime_error("Expected a six-revolute-joint model with tip link_6");
    }
    model.gravity.linear() = Eigen::Vector3d(0.0, 0.0, -9.81);
    model.gravity.angular().setZero();
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
      const auto & joint = joint_names[i];
      const auto link = "link_" + std::to_string(i + 1);
      if (!model.existJointName(joint) || !model.existFrame(link, pinocchio::BODY)) {
        throw std::runtime_error("Missing model joint or link for " + joint);
      }
      const auto joint_id = model.getJointId(joint);
      const auto & frame = model.frames[model.getFrameId(link, pinocchio::BODY)];
      if (model.joints[joint_id].idx_q() != static_cast<int>(i) ||
          model.joints[joint_id].idx_v() != static_cast<int>(i) ||
          frame.parentJoint != joint_id ||
          !frame.placement.rotation().isApprox(Eigen::Matrix3d::Identity(), 1e-10) ||
          !frame.placement.translation().isZero(1e-10)) {
        throw std::runtime_error("Joint order or link-local inertial frame mismatch at " + joint);
      }

      // Existing k2 identification YAML retains its original prefixed link keys.
      const auto entry = yaml["links"]["engibot_arm_" + link];
      const double mass = entry["mass"].as<double>();
      if (!std::isfinite(mass) || mass <= 0.0) throw std::runtime_error("Invalid mass at " + link);
      Eigen::Vector3d first_moment;
      Eigen::Matrix3d inertia_origin;
      for (std::size_t row = 0; row < 3; ++row) {
        first_moment[row] = entry["first_moment"][row].as<double>();
        for (std::size_t col = 0; col < 3; ++col) {
          inertia_origin(row, col) = entry["inertia_origin"][row][col].as<double>();
        }
      }
      const Eigen::Vector3d com = first_moment / mass;
      const Eigen::Matrix3d inertia_com = inertia_origin - mass *
        (com.squaredNorm() * Eigen::Matrix3d::Identity() - com * com.transpose());
      if (!com.allFinite() || !inertia_com.allFinite() ||
          !inertia_com.isApprox(inertia_com.transpose(), 1e-10)) {
        throw std::runtime_error("Invalid center-of-mass inertia at " + link);
      }
      model.inertias[joint_id] = pinocchio::Inertia(mass, com, inertia_com);
    }
    candidate->tip = model.getFrameId("link_6", pinocchio::BODY);
    candidate->data = std::make_unique<pinocchio::Data>(model);
    model_ = std::move(candidate);
    return true;
  } catch (const std::exception & exception) {
    error = exception.what();
    return false;
  }
}

bool ArmModel::gravity(const JointVector & position, JointVector & torque)
{
  torque.setZero();
  if (!model_ || !position.allFinite()) return false;
  torque = pinocchio::computeGeneralizedGravity(model_->model, *model_->data, position);
  return torque.allFinite();
}

bool ArmModel::velocity(const JointVector & position, const JointVector & twist,
  double damping, JointVector & joint_velocity)
{
  joint_velocity.setZero();
  if (!model_ || !position.allFinite() || !twist.allFinite() ||
      !std::isfinite(damping) || damping <= 0.0) return false;

  auto & model = model_->model;
  auto & data = *model_->data;
  Eigen::Matrix<double, 6, 6> jacobian = Eigen::Matrix<double, 6, 6>::Zero();
  pinocchio::computeJointJacobians(model, data, position);
  pinocchio::updateFramePlacements(model, data);
  pinocchio::getFrameJacobian(model, data, model_->tip, pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
  if (!jacobian.allFinite()) return false;
  const Eigen::Matrix<double, 6, 6> normal = jacobian * jacobian.transpose() +
    damping * damping * Eigen::Matrix<double, 6, 6>::Identity();
  const auto solver = normal.ldlt();
  if (solver.info() != Eigen::Success) return false;
  joint_velocity = jacobian.transpose() * solver.solve(twist);
  return joint_velocity.allFinite();
}

bool ArmModel::includes_bounds(const JointVector & lower, const JointVector & upper) const
{
  return model_ && lower.allFinite() && upper.allFinite() &&
    (lower.array() < upper.array()).all() &&
    (lower.array() >= model_->model.lowerPositionLimit.array()).all() &&
    (upper.array() <= model_->model.upperPositionLimit.array()).all();
}
}  // namespace engibot_arm_model_reference
