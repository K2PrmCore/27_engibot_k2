#include "swerve_controller/internal/vehicle_observer.hpp"

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <stdexcept>

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>

namespace engibot_controller::swerve_mpc
{
namespace
{
using Clock = VehicleObserver::Clock;
using TimePoint = VehicleObserver::TimePoint;
constexpr double max_gap_s = 0.1;

std::int64_t nanoseconds(TimePoint time)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
}

// 把有效的 ROS 采集时间戳按接收时刻映射到稳态时钟基准。
template<typename Header>
TimePoint acquisition(const Header & header, std::int64_t ros_ns, double timeout_s)
{
    if (header.frame_id != "dummy_link" || header.stamp.sec < 0 ||
        header.stamp.nanosec >= 1000000000u) {
        return {};
    }
    const auto stamp = header.stamp.sec * 1000000000LL + header.stamp.nanosec;
    if (stamp <= 0 || ros_ns < stamp || (ros_ns - stamp) * 1e-9 > timeout_s) {
        return {};
    }
    return Clock::now() - std::chrono::nanoseconds(ros_ns - stamp);
}
}  // namespace

VehicleObserver::VehicleObserver(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
    use_effort_ = node->get_parameter("mhe.use_effort").as_bool();
    use_acceleration_ = node->get_parameter("mhe.use_imu_acceleration").as_bool();
    apply_ = node->get_parameter("mhe.apply_corrections").as_bool();
    timeout_s_ = node->get_parameter("mhe.timeout_s").as_double();
    observation_timeout_s_ = node->get_parameter("mhe.observation_timeout_s").as_double();
    const double rate = node->get_parameter("mhe.rate_hz").as_double();
    if (!(rate > 10 && rate <= 100 && timeout_s_ > 0 && timeout_s_ <= 0.2 &&
        observation_timeout_s_ > 0 && observation_timeout_s_ <= max_gap_s)) {
        throw std::invalid_argument("车辆 MHE 频率或超时无效");
    }
    interval_ = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1 / rate));
    const auto topic = node->get_parameter("mhe.body_velocity_topic").as_string();
    velocity_ = std::make_shared<realtime_tools::RealtimeBuffer<Observation>>();
    if (!topic.empty()) {
        velocity_subscription_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
            topic, rclcpp::SensorDataQoS().keep_last(1),
            [buffer = velocity_, timeout = observation_timeout_s_, clock = node->get_clock()](
                const geometry_msgs::msg::TwistStamped & msg) {
                const auto & t = msg.twist;
                buffer->writeFromNonRT(Observation{{t.linear.x, t.linear.y, t.angular.z},
                    acquisition(msg.header, clock->now().nanoseconds(), timeout)});
            });
    }
    diagnostics_ = std::make_shared<Diagnostics>();
    diagnostics_timer_ = node->create_wall_timer(std::chrono::seconds(2),
        [d = diagnostics_, logger = node->get_logger(), apply = apply_, timeout = timeout_s_] {
            const auto stamp = d->stamp_ns.load();
            const double age = (nanoseconds(Clock::now()) - stamp) * 1e-9;
            const bool recent = stamp > 0 && age >= 0 && age <= timeout;
            RCLCPP_INFO(logger,
                "车辆 MHE enabled=1 corrections=%d status=%d valid=%d age_s=%.4f "
                "identified=%d applied=%d parameters=%d applied_count=%llu",
                int(apply), d->status.load(), int(recent && d->valid.load()),
                stamp ? age : -1.0, d->identifiable.load(),
                int(recent && d->applied.load()), recent ? d->parameters.load() : 0,
                static_cast<unsigned long long>(d->applied_count.load()));
        });
}

void VehicleObserver::start()
{
    mhe_ = std::make_unique<Mhe>();
    if (!mhe_->initialization_error().empty()) {
        throw std::runtime_error(mhe_->initialization_error());
    }
    invalidate();
}

void VehicleObserver::stop()
{
    if (mhe_) {
        invalidate();
        mhe_.reset();
    }
}

void VehicleObserver::receive_acceleration(const sensor_msgs::msg::Imu & imu, std::int64_t ros_ns)
{
    if (use_acceleration_) {
        const auto & a = imu.linear_acceleration;
        const auto stamp = imu.linear_acceleration_covariance[0] >= 0.0 ?
            acquisition(imu.header, ros_ns, observation_timeout_s_) : TimePoint{};
        acceleration_.writeFromNonRT(Observation{{a.x, a.y, 0.0}, stamp});
    }
}

void VehicleObserver::invalidate()
{
    ++mhe_session_;
    mhe_session_start_ = Clock::now();
    submitted_at_ = {};
    accumulator_ = {};
    sources_ = -1;
    diagnostics_->stamp_ns = 0;
    diagnostics_->applied = false;
    diagnostics_->valid = false;
    if (mhe_) {
        mhe_->invalidate();
    }
}

std::uint64_t VehicleObserver::sample(
    TimePoint now, std::uint64_t generation, std::uint64_t command_session,
    const Feedback & feedback, const JointValues & effort, bool effort_valid, bool enabled)
{
    if (!mhe_) {
        return 0;
    }
    if (!enabled) {
        if (sources_ >= 0) {
            static int c1 = 0;
            if (c1++ < 5 || c1 % 500 == 0)
                std::fprintf(stderr, "[INV] disabled n=%d\n", c1);
            invalidate();
        }
        return mhe_session_;
    }
    if (generation_ != generation || command_session_ != command_session ||
        (submitted_at_ != TimePoint{} &&
        std::chrono::duration<double>(now - submitted_at_).count() > max_gap_s)) {
        static int c2 = 0;
        if (c2++ < 8 || c2 % 500 == 0)
            std::fprintf(stderr, "[INV] gen_cmd n=%d gen=%llu/%llu cmd=%llu/%llu gap=%.4f\n", c2,
                (unsigned long long)generation_, (unsigned long long)generation,
                (unsigned long long)command_session_, (unsigned long long)command_session,
                submitted_at_ != TimePoint{} ?
                    std::chrono::duration<double>(now - submitted_at_).count() : -1.0);
        invalidate();
        generation_ = generation;
        command_session_ = command_session;
    }
    const auto fresh = [&](const Observation & observation) {
        return observation.stamp >= mhe_session_start_ && observation.stamp <= now &&
            std::chrono::duration<double>(now - observation.stamp).count() <= observation_timeout_s_ &&
            std::all_of(observation.values.begin(), observation.values.end(),
                [](double v) { return std::isfinite(v); });
    };
    const auto & velocity = *velocity_->readFromRT();
    const auto & acceleration = *acceleration_.readFromRT();
    const bool has_velocity = fresh(velocity);
    const bool has_acceleration = fresh(acceleration);
    const int sources = int(effort_valid) + 2 * int(has_velocity) + 4 * int(has_acceleration);
    if (sources_ != -1 && sources_ != sources) {
        // 丢弃旧窗口，但保留触发来源切换的新鲜观测。
        static int c3 = 0;
        if (c3++ < 12 || c3 % 500 == 0)
            std::fprintf(stderr, "[INV] sources n=%d src=%d->%d eff=%d vel=%d acc=%d\n", c3,
                sources_, sources, int(effort_valid), int(has_velocity), int(has_acceleration));
        const auto start = mhe_session_start_;
        invalidate();
        mhe_session_start_ = start;
    }
    sources_ = sources;
    auto & sample = sample_;
    sample.generation = mhe_session_;
    sample.stamp_ns = nanoseconds(now);
    sample.torque_valid = effort_valid;
    std::copy_n(effort.begin(), module_count, sample.drive_torque.begin());
    std::copy_n(effort.begin() + module_count, module_count, sample.steer_torque.begin());
    accumulator_.append(sample, max_gap_s);
    if (submitted_at_ != TimePoint{} && now - submitted_at_ < interval_) {
        return mhe_session_;
    }
    sample.feedback.gyro_wz = feedback.gyro_wz;
    sample.feedback.steer_angle = feedback.steer_theta;
    std::copy_n(feedback.omega.begin(), module_count, sample.feedback.drive_omega.begin());
    std::copy_n(feedback.omega.begin() + module_count, module_count, sample.feedback.steer_omega.begin());
    sample.body_velocity_valid = has_velocity;
    sample.body_velocity_measurement = velocity.values;
    sample.acceleration_valid = has_acceleration;
    sample.body_acceleration = {acceleration.values[0], acceleration.values[1]};
    {
        static int sc = 0;
        const bool subok = mhe_->submit(sample);
        if (sc++ < 30)
            std::fprintf(stderr, "[SUB] n=%d t=%.3f el=%.4f int=%.4f ok=%d\n", sc,
                std::chrono::duration<double>(now - mhe_session_start_).count(),
                submitted_at_ != TimePoint{} ?
                    std::chrono::duration<double>(now - submitted_at_).count() : -1.0,
                std::chrono::duration<double>(interval_).count(), int(subok));
        if (subok)
            submitted_at_ = now;
    }
    return mhe_session_;
}

bool VehicleObserver::current(
    std::uint64_t mhe_session, std::int64_t stamp_ns, TimePoint now) const
{
    const auto age = nanoseconds(now) - stamp_ns;
    // 只校验这份 MPC 解采用的估计。后续求解失败由 stage() 让下一拍退回标称模型。
    return mhe_ && mhe_session == mhe_session_ && stamp_ns > 0 && age >= 0 &&
        age * 1e-9 <= timeout_s_;
}

std::int64_t VehicleObserver::stage(
    Solver & solver, std::uint64_t mhe_session, TimePoint sampled_at)
{
    if (!mhe_) {
        return 0;
    }
    Mhe::Estimate e;
    const bool got = mhe_->try_get(e);
    const bool valid = got && e.generation == mhe_session;
    {
        static int counter = 0;
        if (++counter % 125 == 0) {
            std::fprintf(stderr,
                "[MHE DIAG] got=%d e.valid=%d gen=%llu session=%llu samples=%zu iter=%d "
                "status=%d rms=%.4f res=[%.3e %.3e %.3e %.3e] qok=%d samples_cfg=%d\n",
                int(got), int(e.valid),
                static_cast<unsigned long long>(e.generation),
                static_cast<unsigned long long>(mhe_session), e.samples, e.iterations,
                e.solver_status, e.measurement_rms, e.residual_stationarity,
                e.residual_dynamics, e.residual_inequality, e.residual_complementarity,
                int(e.quality_ok()), int(e.samples >= 2));
            std::fprintf(stderr,
                "[MHE PARAM] mass=%.3f yaw=%.3f r=%.4f dJ=%.3e dB=%.4f dC=%.3f dT0=%.4f "
                "sJ=%.3e sB=%.4f sC=%.3f sT0=%.4f ident=%d\n",
                e.mass, e.yaw_inertia, e.wheel_radius,
                e.drive_inertia[0], e.drive_viscous[0], e.drive_coulomb[0], e.drive_offset[0],
                e.steer_inertia[0], e.steer_viscous[0], e.steer_coulomb[0], e.steer_offset[0],
                int(std::count(e.parameter_identifiable.begin(),
                               e.parameter_identifiable.end(), true)));
        }
    }
    diagnostics_->status = e.solver_status;
    diagnostics_->stamp_ns = valid ? e.stamp_ns : 0;
    diagnostics_->valid = valid;
    diagnostics_->identifiable = static_cast<int>(std::count(
        e.parameter_identifiable.begin(), e.parameter_identifiable.end(), true));
    if (apply_ && valid && solver.stage_estimate(
            e, mhe_session, nanoseconds(sampled_at), nanoseconds(Clock::now()), timeout_s_)) {
        return e.stamp_ns;
    }
    return 0;
}

void VehicleObserver::record(const Solver::EstimateUse & use, bool solved)
{
    diagnostics_->applied = solved && use.applied;
    if (solved && use.applied) {
        ++diagnostics_->applied_count;
    }
    diagnostics_->parameters = solved ? static_cast<int>(use.parameters) : 0;
}

}  // namespace engibot_controller::swerve_mpc
