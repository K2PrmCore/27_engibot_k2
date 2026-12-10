#ifndef ENGIBOT_ARM_MODEL_REFERENCE_ARM_MODEL_HPP_
#define ENGIBOT_ARM_MODEL_REFERENCE_ARM_MODEL_HPP_

#include <array>
#include <memory>
#include <string>

#include <Eigen/Core>

namespace engibot_arm_model_reference
{
using JointVector = Eigen::Matrix<double, 6, 1>;

class ArmModel
{
public:
  ArmModel();
  ~ArmModel();

  bool configure(const std::string & urdf, const std::string & inertias,
    const std::array<std::string, 6> & joint_names, std::string & error);
  bool gravity(const JointVector & position, JointVector & torque);
  // Tip twist, linear first, at the tip origin with axes parallel to base_link.
  bool velocity(const JointVector & position, const JointVector & tip_twist,
    double damping, JointVector & joint_velocity);
  bool includes_bounds(const JointVector & lower, const JointVector & upper) const;

private:
  struct ModelData;
  std::unique_ptr<ModelData> model_;
};
}  // namespace engibot_arm_model_reference

#endif
