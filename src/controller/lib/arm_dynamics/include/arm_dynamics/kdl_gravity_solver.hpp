#ifndef KDL_GRAVITY_SOLVER_HPP__
#define KDL_GRAVITY_SOLVER_HPP__

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include <kdl/jntarray.hpp>
#include <kdl_parser/kdl_parser.hpp>

#include <string>
#include <vector>
#include <memory>
#include <cmath>
#include <iostream>
#include <array>


namespace engibot_arm_controller{

inline constexpr std::size_t SolverDof  = 6;

class KdlSolver {
public:
    KdlSolver() = default;
    ~KdlSolver() = default;

    // 传入 URDF 内容字符串（而非文件路径），方便脱离 ROS 节点运行
    bool init(const std::string& urdf_string, const std::string& dummy_link, const std::string& tip_link);
    
    // 计算重力补偿力矩 (传入当前角度，输出前馈力矩)
    bool compute_gravity_torque(const std::array<double, SolverDof > & q_cur, std::array<double, SolverDof > & tau_out);

    size_t get_num_joints() const { return num_joints_; }

private:
    double normalize_angle(double angle);

    KDL::Chain chain_;
    std::shared_ptr<KDL::ChainIdSolver_RNE> id_solver_;
    
    std::shared_ptr<KDL::JntArray> q_kdl_, dq_kdl_, ddq_kdl_, tau_kdl_;
    std::shared_ptr<std::vector<KDL::Wrench>> extau_kdl_;
    
    size_t num_joints_ = 0;
};




}






#endif  //KDL_GRAVITY_SOLVER_HPP__
