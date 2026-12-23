#ifndef ENGIBOT_CONTROL__KINEMATICS_BASE_HPP_
#define ENGIBOT_CONTROL__KINEMATICS_BASE_HPP_

#include <string>

namespace engibot_control
{

// 运动学接口：正运动学与空间雅可比。
// 空间雅可比采用 Pinocchio 的 LOCAL_WORLD_ALIGNED 参考系：参考点位于末端坐标系
// 原点，轴向与基座/世界坐标系对齐；因此其三维线速度与角速度可直接与末端原点
// 平移误差、世界系下的 log3 姿态误差配对使用。
template<typename JointVector, typename Pose, typename Jacobian>
class KinematicsBase
{
public:
    virtual ~KinematicsBase() = default;

    virtual bool compute_fk(
        const JointVector & q, const std::string & frame_name, Pose & pose) = 0;
    virtual bool compute_spatial_jacobian(
        const JointVector & q, const std::string & frame_name, Jacobian & J_spatial) = 0;
};

}  // namespace engibot_control

#endif  // ENGIBOT_CONTROL__KINEMATICS_BASE_HPP_
