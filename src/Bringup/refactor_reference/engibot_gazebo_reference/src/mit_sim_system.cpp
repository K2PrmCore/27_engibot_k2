#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz_ros2_control/gz_system_interface.hpp>
#include <ignition/gazebo/components/JointAxis.hh>
#include <ignition/gazebo/components/JointForceCmd.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointTransmittedWrench.hh>
#include <ignition/gazebo/components/JointType.hh>
#include <ignition/gazebo/components/JointVelocity.hh>
#include <pluginlib/class_list_macros.hpp>

namespace engibot_gazebo_reference
{
namespace components = ignition::gazebo::components;
using ignition::gazebo::Entity;
using ignition::gazebo::EntityComponentManager;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class MitSimSystem final : public gz_ros2_control::GazeboSimSystemInterface
{
  enum Command {Position, Velocity, Effort, Kp, Kd, Enable};
  enum State {JointPosition, JointVelocity, JointEffort, FeedbackAge, ErrorLabel};
  static constexpr std::array command_names{"position", "velocity", "effort", "kp", "kd", "enable"};
  static constexpr std::array state_names{"position", "velocity", "effort", "feedback_age", "error_label"};
  static constexpr std::size_t joint_count = 16;
  static constexpr int64_t sample_timeout_ns = 50000000;
  static constexpr auto wall_timeout = std::chrono::milliseconds(200);
  using SteadyClock = std::chrono::steady_clock;

  struct Joint
  {
    std::string name;
    Entity entity = ignition::gazebo::kNullEntity;
    ignition::math::Vector3d axis;
    double effort_limit = 0.0;
    std::array<double, command_names.size()> command{};
    std::array<double, state_names.size()> state{};
    bool valid = false;
    bool driving = false;
  };

public:
  bool initSim(
    rclcpp::Node::SharedPtr & node, std::map<std::string, Entity> & entities,
    const hardware_interface::HardwareInfo & info,
    EntityComponentManager & ecm, int & /*update_rate*/) override
  {
    if (info.joints.size() != joints_.size() || entities.size() != joints_.size()) {
      RCLCPP_ERROR(node->get_logger(), "Expected 16 model joints and 16 control joints");
      return false;
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto & declared = info.joints[i];
      auto & joint = joints_[i];
      const auto entity = entities.find(declared.name);
      if (entity == entities.end() ||
        !matches(declared.command_interfaces, command_names) ||
        !matches(declared.state_interfaces, state_names))
      {
        RCLCPP_ERROR(node->get_logger(), "Missing joint or wrong interfaces: %s", declared.name.c_str());
        return false;
      }
      joint.name = declared.name;
      joint.entity = entity->second;
      for (std::size_t field = 0; field < command_names.size(); ++field) {
        command_keys_[i * command_names.size() + field] = joint.name + "/" + command_names[field];
      }
      const auto * type = ecm.Component<components::JointType>(joint.entity);
      if (!type || (type->Data() != sdf::JointType::REVOLUTE &&
        type->Data() != sdf::JointType::CONTINUOUS))
      {
        RCLCPP_ERROR(node->get_logger(), "Expected an angular joint: %s", joint.name.c_str());
        return false;
      }
      const auto * axis = ecm.Component<components::JointAxis>(joint.entity);
      try {
        const auto & limit = declared.parameters.at("sim_effort_limit");
        std::size_t end = 0;
        joint.effort_limit = std::stod(limit, &end);
        if (end != limit.size() || !std::isfinite(joint.effort_limit) || joint.effort_limit <= 0.0) {
          throw std::invalid_argument("expected a positive finite torque limit");
        }
      } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "%s sim_effort_limit: %s", joint.name.c_str(), error.what());
        return false;
      }
      if (!axis || !axis->Data().Xyz().IsFinite() || axis->Data().Xyz().Length() < 1e-9) {
        RCLCPP_ERROR(node->get_logger(), "Missing angular joint axis: %s", joint.name.c_str());
        return false;
      }
      joint.axis = axis->Data().Xyz().Normalized();
      if (!ecm.Component<components::JointPosition>(joint.entity)) {
        ecm.CreateComponent(joint.entity, components::JointPosition());
      }
      if (!ecm.Component<components::JointVelocity>(joint.entity)) {
        ecm.CreateComponent(joint.entity, components::JointVelocity());
      }
      if (!ecm.Component<components::JointTransmittedWrench>(joint.entity)) {
        ecm.CreateComponent(joint.entity, components::JointTransmittedWrench());
      }
      if (ecm.Component<components::JointForceCmd>(joint.entity)) {
        RCLCPP_ERROR(node->get_logger(), "JointForceCmd already owned: %s", joint.name.c_str());
        return false;
      }
      ecm.CreateComponent(joint.entity, components::JointForceCmd({0.0}));
      invalidate(joint);
    }
    ecm_ = &ecm;
    return true;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> handles;
    handles.reserve(joints_.size() * command_names.size());
    for (auto & joint : joints_) {
      for (std::size_t i = 0; i < command_names.size(); ++i) {
        handles.emplace_back(joint.name, command_names[i], &joint.command[i]);
      }
    }
    return handles;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> handles;
    handles.reserve(joints_.size() * state_names.size());
    for (auto & joint : joints_) {
      for (std::size_t i = 0; i < state_names.size(); ++i) {
        handles.emplace_back(joint.name, state_names[i], &joint.state[i]);
      }
    }
    return handles;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    disarm();
    active_ = true;
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    disarm();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {
    disarm();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    disarm();
    return CallbackReturn::SUCCESS;
  }

  return_type prepare_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override
  {
    const auto whole_robot = [this](const std::vector<std::string> & keys) {
      const auto count = count_commands(keys);
      return count == 0 || count == command_keys_.size();
    };
    return whole_robot(start) && whole_robot(stop) ? return_type::OK : return_type::ERROR;
  }

  return_type perform_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override
  {
    const bool starting = count_commands(start) == command_keys_.size();
    if (starting || count_commands(stop) != 0) {
      reset_commands();
      controller_claimed_ = starting;
    }
    return return_type::OK;
  }

  return_type read(const rclcpp::Time & time, const rclcpp::Duration &) override
  {
    for (auto & joint : joints_) {
      const auto * position = ecm_->Component<components::JointPosition>(joint.entity);
      const auto * velocity = ecm_->Component<components::JointVelocity>(joint.entity);
      const auto * wrench = ecm_->Component<components::JointTransmittedWrench>(joint.entity);
      if (!position || position->Data().empty() || !velocity || velocity->Data().empty() ||
        !wrench || !wrench->Data().has_torque())
      {
        invalidate(joint);
        continue;
      }
      const double q = position->Data().front();
      const double dq = velocity->Data().front();
      const auto & torque = wrench->Data().torque();
      const double effort = joint.axis.Dot({torque.x(), torque.y(), torque.z()});
      if (!std::isfinite(q) || !std::isfinite(dq) || !std::isfinite(effort)) {
        invalidate(joint);
        continue;
      }
      joint.valid = true;
      joint.state = {q, dq, effort, 0.0, joint.driving ? 1.0 : 0.0};
    }
    sample_ns_ = time.nanoseconds();
    return return_type::OK;
  }

  return_type write(const rclcpp::Time & time, const rclcpp::Duration &) override
  {
    const int64_t sim_ns = time.nanoseconds();
    const auto now = SteadyClock::now();
    if (last_sim_ns_ >= 0 && sim_ns < last_sim_ns_) {
      clock_rewound_ = true;
    }
    const bool advancing = sim_ns > last_sim_ns_;
    const bool wall_gap = last_sim_ns_ >= 0 && now - last_progress_ > wall_timeout;
    if (!advancing || wall_gap) {
      needs_release_ = true;
    }
    if (advancing) {
      last_progress_ = now;
    }
    last_sim_ns_ = sim_ns;

    const bool fresh_feedback = sample_ns_ >= 0 && sim_ns >= sample_ns_ &&
      sim_ns - sample_ns_ <= sample_timeout_ns;
    const bool may_drive = active_ && controller_claimed_ && advancing &&
      !wall_gap && !clock_rewound_ && fresh_feedback;
    const bool released = std::all_of(joints_.begin(), joints_.end(), [](const Joint & joint) {
      return joint.command[Enable] == 0.0;
    });
    if (may_drive && released) {
      needs_release_ = false;
    }
    for (auto & joint : joints_) {
      const auto & c = joint.command;
      const auto * force = ecm_->Component<components::JointForceCmd>(joint.entity);
      joint.driving = false;
      double torque = 0.0;
      if (may_drive && !needs_release_ && joint.valid && c[Enable] == 1.0 &&
        c[Kp] >= 0.0 && c[Kd] >= 0.0 &&
        std::all_of(c.begin(), c.end(), [](double value) {return std::isfinite(value);}))
      {
        const double mit = c[Effort] + c[Kp] * (c[Position] - joint.state[JointPosition]) +
          c[Kd] * (c[Velocity] - joint.state[JointVelocity]);
        if (std::isfinite(mit)) {
          torque = std::clamp(mit, -joint.effort_limit, joint.effort_limit);
          joint.driving = force && !force->Data().empty();
        }
      }
      set_force(joint, torque);
    }
    return return_type::OK;
  }

private:
  template<typename InterfaceList, std::size_t N>
  static bool matches(const InterfaceList & list, const std::array<const char *, N> & names)
  {
    return list.size() == names.size() &&
      std::equal(list.begin(), list.end(), names.begin(), [](const auto & entry, const char * name) {
        return entry.name == name;
      });
  }

  static void invalidate(Joint & joint)
  {
    joint.valid = false;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    joint.state = {nan, nan, nan, std::numeric_limits<double>::infinity(), 2.0};
  }

  void set_force(const Joint & joint, double torque)
  {
    auto * force = ecm_->Component<components::JointForceCmd>(joint.entity);
    if (force && !force->Data().empty()) {
      force->Data().front() = torque;
    }
  }

  std::size_t count_commands(const std::vector<std::string> & keys) const
  {
    return std::count_if(command_keys_.begin(), command_keys_.end(), [&keys](const auto & key) {
      return std::find(keys.begin(), keys.end(), key) != keys.end();
    });
  }

  void disarm()
  {
    active_ = false;
    controller_claimed_ = false;
    reset_commands();
  }

  void reset_commands()
  {
    needs_release_ = true;
    for (auto & joint : joints_) {
      joint.command.fill(0.0);
      joint.driving = false;
      if (ecm_) {
        set_force(joint, 0.0);
      }
    }
  }

  EntityComponentManager * ecm_ = nullptr;
  std::array<Joint, joint_count> joints_{};
  std::array<std::string, joint_count * command_names.size()> command_keys_;
  int64_t last_sim_ns_ = -1;
  int64_t sample_ns_ = -1;
  SteadyClock::time_point last_progress_{};
  bool active_ = false;
  bool controller_claimed_ = false;
  bool needs_release_ = true;
  bool clock_rewound_ = false;
};
}

PLUGINLIB_EXPORT_CLASS(
  engibot_gazebo_reference::MitSimSystem, gz_ros2_control::GazeboSimSystemInterface)
