#include "mujoco_system.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>

#include <pluginlib/class_list_macros.hpp>

namespace engibot_mujoco
{
namespace
{
constexpr std::int64_t max_period_ns = 100'000'000;  // Controller feedback timeout, 100 ms.
constexpr double snapshot_period = 0.01;  // 100 Hz, simulation time.
constexpr std::int64_t publish_period_ns = 5'000'000;  // Reference chassis IMU, 200 Hz.
}  // namespace

MujocoSystem::DriveTelemetry::DriveTelemetry(rclcpp::Node & node, const std::string & topic,
    const mjModel & model, const std::vector<Joint> & joints)
: publisher(node.create_publisher<Snapshot>(topic, rclcpp::SensorDataQoS().keep_last(1))),
  geom_names(node.create_publisher<std_msgs::msg::String>(
      topic + "/geoms", rclcpp::QoS(1).transient_local())),
  wheel_by_body(model.nbody, -1)
{
    auto & message = publisher.msg_;
    auto & dim = message.layout.dim.emplace_back();
    dim.label = "time,control_count,period_avg_ms,period_max_ms,"
        "collision_count,collision_force_n,collision_peak_n,collision_steps";
    for (std::size_t i = 0; i < wheel_bodies.size(); ++i) {
        const std::string wheel = wheel_bodies[i];
        const auto prefix = wheel.substr(0, wheel.rfind("_wheel"));
        const auto name = prefix + "_steer2dummy_joint";
        const auto axis = std::find_if(joints.begin(), joints.end(),
            [&](const Joint & joint) { return joint.name == name; });
        const int body = mj_name2id(&model, mjOBJ_BODY, wheel.c_str());
        if (body <= 0 || axis == joints.end()) {
            throw std::runtime_error("找不到舵轮遥测关节：" + name);
        }
        wheel_by_body[body] = static_cast<int>(i);
        steering[i] = axis - joints.begin();
        dim.label += "," + prefix + "_normal_n," + prefix + "_slip_mps";
    }
    for (const auto & joint : joints) {
        dim.label += "," + joint.name + "_effort";
    }
    for (const auto index : steering) {
        dim.label += "," + joints[index].name + "_target_rad";
    }
    dim.label += ",ccd_tolerance,collision_peak_time,collision_geom_a,collision_geom_b,"
        "collision_normal_x,collision_normal_y,collision_normal_z,downward_wheel_contacts";
    for (const char * name : wheel_bodies) {
        const std::string wheel = name;
        dim.label += "," + wheel.substr(0, wheel.rfind("_wheel")) + "_steer_load_nm";
    }
    dim.size = 1 + std::count(dim.label.begin(), dim.label.end(), ',');
    dim.stride = dim.size;
    message.data.resize(dim.size);

    // Keep the name table off the control thread and out of the 100 Hz payload.
    std_msgs::msg::String names;
    for (int id = 0; id < model.ngeom; ++id) {
        const char * name = mj_id2name(&model, mjOBJ_GEOM, id);
        const char * body = mj_id2name(&model, mjOBJ_BODY, model.geom_bodyid[id]);
        if (id) {
            names.data += '\n';
        }
        names.data += name ? name : std::string(body ? body : "geom") + "#" + std::to_string(id);
    }
    geom_names->publish(names);
}

int MujocoSystem::DriveTelemetry::supporting_wheel(
    const mjModel & model, const mjContact & contact) const
{
    // The scene is fixed to body 0. Orient the normal from the scene to the tyre.
    // Slopes up to 45 degrees support a wheel. A wall counts as a collision.
    constexpr double min_up = 0.7071067811865475;
    if (contact.geom[0] < 0 || contact.geom[1] < 0) {
        return -1;
    }
    const int a = model.geom_bodyid[contact.geom[0]];
    const int b = model.geom_bodyid[contact.geom[1]];
    if (a == 0 && contact.frame[2] >= min_up) {
        return wheel_by_body[b];
    }
    if (b == 0 && -contact.frame[2] >= min_up) {
        return wheel_by_body[a];
    }
    return -1;
}

void MujocoSystem::DriveTelemetry::record_step(const mjModel & model, const mjData & data)
{
    // Retain short impacts between samples without publishing at the physics rate.
    interval.collision_count = 0;
    interval.collision_force_n = 0.0;
    for (int i = 0; i < data.ncon; ++i) {
        const auto & contact = data.contact[i];
        if (contact.efc_address < 0 || supporting_wheel(model, contact) >= 0) {
            continue;
        }
        mjtNum force[6];
        mj_contactForce(&model, &data, i, force);
        if (force[0] > 0.0) {
            ++interval.collision_count;
            interval.collision_force_n += force[0];
            // Orient scene contacts from the scene towards the robot. For self
            // contacts retain MuJoCo's geom[0] -> geom[1] convention.
            const int a = contact.geom[0], b = contact.geom[1];
            const bool swap = b >= 0 && model.geom_bodyid[b] == 0;
            const int first = swap ? b : a;
            const int second = swap ? a : b;
            const double sign = swap ? -1.0 : 1.0;
            if (first >= 0 && second >= 0 && model.geom_bodyid[first] == 0 &&
                wheel_by_body[model.geom_bodyid[second]] >= 0 && sign * contact.frame[2] < 0.0) {
                ++interval.downward_wheel_contacts;
            }
            if (force[0] > interval.collision_peak_n) {
                interval.collision_peak_n = force[0];
                interval.collision_peak_time = data.time;
                interval.geom_a = first;
                interval.geom_b = second;
                for (int axis = 0; axis < 3; ++axis) {
                    interval.normal[axis] = sign * contact.frame[axis];
                }
            }
        }
    }
    if (interval.collision_count) {
        ++interval.collision_steps;
    }
}

void MujocoSystem::DriveTelemetry::publish(
    const mjModel & model, const mjData & data, const std::vector<Joint> & joints)
{
    if (!interval.control_count || !publisher.trylock()) {
        return;
    }
    auto out = publisher.msg_.data.begin();
    *out++ = data.time;
    *out++ = interval.control_count;
    *out++ = interval.period_sum_ns * 1e-6 / interval.control_count;
    *out++ = interval.period_max_ns * 1e-6;
    *out++ = interval.collision_count;
    *out++ = interval.collision_force_n;
    *out++ = interval.collision_peak_n;
    *out++ = interval.collision_steps;

    // Use the final solved step's contact frame, velocity and force together.
    // The terrain is static, so the tyre's contact-point velocity is relative.
    std::array<double, wheel_bodies.size()> normal{}, weighted_slip{};
    for (int i = 0; i < data.ncon; ++i) {
        const auto & contact = data.contact[i];
        if (contact.efc_address < 0) {
            continue;
        }
        const int wheel = supporting_wheel(model, contact);
        if (wheel < 0) {
            continue;
        }
        mjtNum force[6];
        mj_contactForce(&model, &data, i, force);
        if (force[0] <= 0.0) {
            continue;
        }
        const int a = model.geom_bodyid[contact.geom[0]];
        const int body = a == 0 ? model.geom_bodyid[contact.geom[1]] : a;
        mjtNum velocity[6];
        mju_transformSpatial(velocity, data.cvel + 6 * body, 0, contact.pos,
            data.subtree_com + 3 * model.body_rootid[body], nullptr);
        const double slip = std::hypot(mju_dot3(velocity + 3, contact.frame + 3),
            mju_dot3(velocity + 3, contact.frame + 6));
        normal[wheel] += force[0];
        weighted_slip[wheel] += force[0] * slip;
    }
    for (std::size_t i = 0; i < normal.size(); ++i) {
        *out++ = normal[i];
        *out++ = normal[i] > 0.0 ? weighted_slip[i] / normal[i] : 0.0;
    }
    for (const auto & joint : joints) {
        *out++ = joint.motor_effort;
    }
    for (const auto index : steering) {
        const auto & joint = joints[index];
        *out++ = joint.enabled ?
            std::clamp(joint.command.position, joint.limits.lower, joint.limits.upper) :
            data.qpos[joint.qpos];
    }
    *out++ = model.opt.ccd_tolerance;
    *out++ = interval.collision_peak_time;
    *out++ = interval.geom_a;
    *out++ = interval.geom_b;
    out = std::copy(interval.normal.begin(), interval.normal.end(), out);
    *out++ = interval.downward_wheel_contacts;
    for (const auto index : steering) {
        *out++ = joints[index].steer_load_nm;
    }
    publisher.unlockAndPublish();
    interval = {};
}

MujocoSystem::CallbackReturn MujocoSystem::on_init(const hardware_interface::HardwareInfo & info)
{
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
        return CallbackReturn::ERROR;
    }
    try {
        load_model();
        RCLCPP_INFO(rclcpp::get_logger("engibot_mujoco"),
            "MuJoCo %s：%zu 个受控关节，nq=%lld，nv=%lld，timestep=%.6f s，ccd_tolerance=%g",
            mj_versionString(), joints_.size(), static_cast<long long>(model_->nq),
            static_cast<long long>(model_->nv), model_->opt.timestep, model_->opt.ccd_tolerance);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger("engibot_mujoco"), "模型错误：%s", error.what());
        return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
}

MujocoSystem::CallbackReturn MujocoSystem::on_configure(const rclcpp_lifecycle::State &)
{
    if (!model_) {
        return CallbackReturn::ERROR;
    }
    fault_ = false;
    data_.reset(mj_makeData(model_.get()));
    if (!data_) {
        fail("无法分配 mjData");
        return CallbackReturn::ERROR;
    }
    clear_commands();
    // Preserve the URDF reference pose in qpos0.
    for (const auto & joint : joints_) {
        if (joint.startup_lock >= 0) {
            data_->qpos[joint.qpos] = model_->eq_data[mjNEQDATA * joint.startup_lock];
        }
    }
    mj_forward(model_.get(), data_.get());
    if (!valid_state()) {
        fail("初始状态无效");
        return CallbackReturn::ERROR;
    }
    last_feedback_ = Clock::now();
    const auto & params = info_.hardware_parameters;
    const auto viewer = params.find("viewer_topic");
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    try {
        if (chassis_dof_ >= 0 || viewer != params.end()) {
            node_ = std::make_shared<rclcpp::Node>(
                "engibot_mujoco", rclcpp::NodeOptions().use_global_arguments(false));
        }
        if (chassis_dof_ >= 0) {
            imu_ = std::make_unique<realtime_tools::RealtimePublisher<Imu>>(
                node_->create_publisher<Imu>(params.at("imu_topic"), qos));
            pose_ = std::make_unique<realtime_tools::RealtimePublisher<Pose>>(
                node_->create_publisher<Pose>(params.at("pose_topic"), qos));
            imu_->msg_.header.frame_id = params.at("chassis_link");
            imu_->msg_.linear_acceleration_covariance[0] = -1.0;
            pose_->msg_.header.frame_id = "world";
        }
    } catch (const std::exception & error) {
        fail(error.what());
        return CallbackReturn::ERROR;
    }
    if (viewer != params.end()) {
        try {
            snapshot_ = std::make_unique<realtime_tools::RealtimePublisher<Snapshot>>(
                node_->create_publisher<Snapshot>(viewer->second, qos));
            snapshot_->msg_ = make_snapshot(*model_);
            next_snapshot_time_ = 0.0;
            publish_snapshot();
        } catch (const std::exception & error) {
            snapshot_.reset();
            RCLCPP_WARN(rclcpp::get_logger("engibot_mujoco"),
                "视图快照已禁用：%s", error.what());
        }
    }
    const auto telemetry = params.find("telemetry_topic");
    if (snapshot_ && chassis_dof_ >= 0 && telemetry != params.end() && !telemetry->second.empty()) {
        try {
            telemetry_ = std::make_unique<DriveTelemetry>(*node_, telemetry->second, *model_, joints_);
        } catch (const std::exception & error) {
            RCLCPP_WARN(rclcpp::get_logger("engibot_mujoco"),
                "驾驶遥测已禁用：%s", error.what());
        }
    }
    read_feedback();
    return CallbackReturn::SUCCESS;
}

MujocoSystem::CallbackReturn MujocoSystem::on_activate(const rclcpp_lifecycle::State &)
{
    if (!data_ || fault_) {
        return CallbackReturn::ERROR;
    }
    clear_commands();
    mj_forward(model_.get(), data_.get());
    if (!valid_state()) {
        fail("使能状态无效");
        return CallbackReturn::ERROR;
    }
    active_ = true;
    last_feedback_ = Clock::now();
    read_feedback();
    return CallbackReturn::SUCCESS;
}

MujocoSystem::CallbackReturn MujocoSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
    publish_snapshot();
    clear_commands();
    return CallbackReturn::SUCCESS;
}

MujocoSystem::CallbackReturn MujocoSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
    release_data();
    return CallbackReturn::SUCCESS;
}

MujocoSystem::CallbackReturn MujocoSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
    release_data();
    return CallbackReturn::SUCCESS;
}

MujocoSystem::CallbackReturn MujocoSystem::on_error(const rclcpp_lifecycle::State &)
{
    fault_ = true;
    release_data();
    return CallbackReturn::SUCCESS;
}

void MujocoSystem::clear_commands()
{
    active_ = false;
    remainder_ns_ = 0;
    publish_elapsed_ns_ = 0;
    if (telemetry_) {
        telemetry_->interval = {};
    }
    if (data_) {
        std::fill_n(data_->qfrc_applied, model_->nv, 0.0);
    }
    for (auto & joint : joints_) {
        joint.command = {};
        joint.motor_effort = 0.0;
        joint.enabled = false;
        joint.feedback.effort = 0.0;
        joint.feedback.error_label = fault_ ? std::numeric_limits<double>::quiet_NaN() : 0.0;
        if (fault_ || !data_) {
            joint.feedback.feedback_age = std::numeric_limits<double>::infinity();
        }
    }
}

void MujocoSystem::release_data()
{
    telemetry_.reset();
    snapshot_.reset();
    imu_.reset();
    pose_.reset();
    node_.reset();
    data_.reset();
    clear_commands();
}

MujocoSystem::ReturnType MujocoSystem::fail(const char * reason)
{
    fault_ = true;
    clear_commands();
    RCLCPP_ERROR(rclcpp::get_logger("engibot_mujoco"), "仿真已停止：%s", reason);
    return ReturnType::ERROR;
}

std::vector<hardware_interface::CommandInterface> MujocoSystem::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> interfaces;
    interfaces.reserve(joints_.size() * 6);
    for (auto & joint : joints_) {
        interfaces.emplace_back(joint.name, "position", &joint.command.position);
        interfaces.emplace_back(joint.name, "velocity", &joint.command.velocity);
        interfaces.emplace_back(joint.name, "effort", &joint.command.effort);
        interfaces.emplace_back(joint.name, "kp", &joint.command.kp);
        interfaces.emplace_back(joint.name, "kd", &joint.command.kd);
        interfaces.emplace_back(joint.name, "enable", &joint.command.enable);
    }
    return interfaces;
}

std::vector<hardware_interface::StateInterface> MujocoSystem::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;
    interfaces.reserve(joints_.size() * 5);
    for (auto & joint : joints_) {
        interfaces.emplace_back(joint.name, "position", &joint.feedback.position);
        interfaces.emplace_back(joint.name, "velocity", &joint.feedback.velocity);
        interfaces.emplace_back(joint.name, "effort", &joint.feedback.effort);
        interfaces.emplace_back(joint.name, "feedback_age", &joint.feedback.feedback_age);
        interfaces.emplace_back(joint.name, "error_label", &joint.feedback.error_label);
    }
    return interfaces;
}

bool MujocoSystem::valid_state() const
{
    // MuJoCo can auto-reset unstable states to finite values. Check warning counters too.
    for (const auto & warning : data_->warning) {
        if (warning.number) {
            return false;
        }
    }
    const auto valid = [](const mjtNum * values, mjtSize count) {
        return std::all_of(values, values + count, [](mjtNum value) { return !mju_isBad(value); });
    };
    return std::isfinite(data_->time) && valid(data_->qpos, model_->nq) &&
        valid(data_->qvel, model_->nv) && valid(data_->qacc, model_->nv);
}

void MujocoSystem::read_feedback()
{
    const double age = std::chrono::duration<double>(Clock::now() - last_feedback_).count();
    for (auto & joint : joints_) {
        joint.feedback.position = data_->qpos[joint.qpos];
        joint.feedback.velocity = data_->qvel[joint.dof];
        joint.feedback.effort = joint.motor_effort;
        joint.feedback.feedback_age = age;
        joint.feedback.error_label = joint.enabled ? 1.0 : 0.0;
    }
}

void MujocoSystem::publish_snapshot()
{
    if (snapshot_ && snapshot_->trylock()) {
        capture_snapshot(*model_, *data_, snapshot_->msg_);
        snapshot_->unlockAndPublish();
        next_snapshot_time_ = data_->time + snapshot_period;
        if (telemetry_) {
            telemetry_->publish(*model_, *data_, joints_);
        }
    }
}

void MujocoSystem::publish_chassis(const rclcpp::Time & time)
{
    // Free-joint qpos = world xyz + wxyz. Angular qvel is in the chassis frame.
    const auto * q = data_->qpos + chassis_qpos_;
    const auto * omega = data_->qvel + chassis_dof_ + 3;
    geometry_msgs::msg::Quaternion orientation;
    orientation.w = q[3];
    orientation.x = q[4];
    orientation.y = q[5];
    orientation.z = q[6];
    if (imu_->trylock()) {
        auto & msg = imu_->msg_;
        msg.header.stamp = time;
        msg.orientation = orientation;
        msg.angular_velocity.x = omega[0];
        msg.angular_velocity.y = omega[1];
        msg.angular_velocity.z = omega[2];
        imu_->unlockAndPublish();
    }
    if (pose_->trylock()) {
        auto & msg = pose_->msg_;
        msg.header.stamp = time;
        msg.pose.orientation = orientation;
        msg.pose.position.x = q[0];
        msg.pose.position.y = q[1];
        msg.pose.position.z = q[2];
        pose_->unlockAndPublish();
    }
}

MujocoSystem::ReturnType MujocoSystem::read(const rclcpp::Time & time, const rclcpp::Duration &)
{
    if (fault_ || !data_) {
        return ReturnType::ERROR;
    }
    read_feedback();
    if (active_ && imu_ && publish_elapsed_ns_ >= publish_period_ns) {
        publish_elapsed_ns_ %= publish_period_ns;
        if (Clock::now() - last_feedback_ <= std::chrono::nanoseconds(max_period_ns)) {
            publish_chassis(time);
        }
    }
    return ReturnType::OK;
}

MujocoSystem::ReturnType MujocoSystem::write(
    const rclcpp::Time &, const rclcpp::Duration & period)
{
    if (fault_ || !data_) {
        return ReturnType::ERROR;
    }
    if (!active_) {
        return ReturnType::OK;
    }
    const std::int64_t period_ns = period.nanoseconds();
    if (period_ns < 0 || period_ns > max_period_ns) {
        return fail("控制周期无效或时钟跳变");
    }
    for (auto & joint : joints_) {
        if (!joint.command.valid()) {
            return fail("MIT 命令无效");
        }
        if (joint.command.enable == 0.0) {
            joint.enabled = false;
            joint.motor_effort = 0.0;
            data_->qfrc_applied[joint.dof] = -joint.steer_load_nm;
        } else if (joint.startup_lock >= 0 && joint.enabled) {
            // The first enable only acknowledges the handshake. Release on the
            // following command and leave the lock open on subsequent disables.
            data_->eq_active[joint.startup_lock] = false;
        }
    }

    // One common accumulator for all joints. Hold commands across substeps, not PD torques.
    if (telemetry_) {
        auto & interval = telemetry_->interval;
        ++interval.control_count;
        interval.period_sum_ns += period_ns;
        interval.period_max_ns = std::max(interval.period_max_ns, period_ns);
    }
    remainder_ns_ += period_ns;
    while (remainder_ns_ >= step_ns_) {
        for (auto & joint : joints_) {
            joint.motor_effort = mit_effort(joint.command, joint.limits,
                data_->qpos[joint.qpos], data_->qvel[joint.dof]);
            // A signed external load persists with the motor off. Only motor
            // torque is limited and reported to the observer and drive log.
            data_->qfrc_applied[joint.dof] = joint.motor_effort - joint.steer_load_nm;
            joint.enabled = joint.command.enable == 1.0;
        }
        mj_step(model_.get(), data_.get());
        if (!valid_state()) {
            return fail("MuJoCo 警告或动力学状态无效");
        }
        if (telemetry_) {
            telemetry_->record_step(*model_, *data_);
        }
        remainder_ns_ -= step_ns_;
        if (imu_) {
            publish_elapsed_ns_ += step_ns_;
        }
        last_feedback_ = Clock::now();
    }
    if (snapshot_ && data_->time >= next_snapshot_time_) {
        publish_snapshot();
    }
    return ReturnType::OK;
}

}  // namespace engibot_mujoco

PLUGINLIB_EXPORT_CLASS(engibot_mujoco::MujocoSystem, hardware_interface::SystemInterface)
