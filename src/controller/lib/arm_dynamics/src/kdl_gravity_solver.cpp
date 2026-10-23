#include "arm_dynamics/kdl_gravity_solver.hpp"


namespace engibot_arm_controller{

bool KdlSolver::init(const std::string& urdf_string, const std::string& dummy_link, const std::string& tip_link) {
    if (urdf_string.empty()) {
        std::cerr << "[KdlSolver] URDF空" << std::endl;
        return false;
    }

    KDL::Tree kdl_tree;
    if (!kdl_parser::treeFromString(urdf_string, kdl_tree)) {
        std::cerr << "[KdlSolver] 无法从 URDF 字符串解析 Tree!" << std::endl;
        return false;
    }

    if (!kdl_tree.getChain(dummy_link, tip_link, chain_)) {
        std::cerr << "[KdlSolver] 无法提取运动学链: " << dummy_link << " -> " << tip_link << std::endl;
        return false;
    }

    num_joints_ = chain_.getNrOfJoints();
    q_kdl_ = std::make_shared<KDL::JntArray>(num_joints_);
    dq_kdl_ = std::make_shared<KDL::JntArray>(num_joints_);
    ddq_kdl_ = std::make_shared<KDL::JntArray>(num_joints_);
    tau_kdl_ = std::make_shared<KDL::JntArray>(num_joints_);
    extau_kdl_ = std::make_shared<std::vector<KDL::Wrench>>(chain_.getNrOfSegments(), KDL::Wrench::Zero());
    
    // 初始化 RNE 逆动力学求解器 (设置重力矢量 -9.81)
    id_solver_ = std::make_shared<KDL::ChainIdSolver_RNE>(chain_, KDL::Vector(0, 0, -9.81));
    
    return true;
}

double KdlSolver::normalize_angle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

bool KdlSolver::compute_gravity_torque(const std::array<double, SolverDof> & q_cur, std::array<double, SolverDof> & tau_out) {
    if (q_cur.size() != num_joints_ || !id_solver_) return false;

    for (size_t i = 0; i < num_joints_; i++) {
        (*q_kdl_)(i) = normalize_angle(q_cur[i]);
        (*dq_kdl_)(i) = 0.0;
        (*ddq_kdl_)(i) = 0.0;
    }

    // 解算逆动力学
    if (id_solver_->CartToJnt(
            *q_kdl_, *dq_kdl_, *ddq_kdl_, *extau_kdl_, *tau_kdl_) < 0) {
        return false;
    }

    for (size_t i = 0; i < num_joints_; ++i) {
        tau_out[i] = (*tau_kdl_)(i);
    }
    return true;
}

}