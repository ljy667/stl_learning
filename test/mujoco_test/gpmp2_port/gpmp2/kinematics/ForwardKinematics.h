/**
 *  @file  ForwardKinematics.h
 *  @brief 运动学抽象基类（配置空间 → 三维工作空间）
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/ForwardKinematics.h
 *
 *  ── 移植改动（仅接口层，无数学改动）────────────────────────────────
 *  | 上游                                  | 移植后                        |
 *  |---------------------------------------|-------------------------------|
 *  | boost::optional<const Velocity&>      | OptionalRef<const Velocity>   |
 *  | boost::optional<std::vector<X>&>      | OptionalRef<std::vector<X>>   |
 *  | boost::none                           | nullptr                       |
 *  | size_t                                | std::size_t                   |
 *
 *  用 OptionalRef（见 base/OptionalRef.h）而不是 std::optional<reference_wrapper>，
 *  是为了让上游 obstacle/ planner/ 里的调用点（直接传裸引用）能零改动搬过来。
 *
 *  ── 三个雅可比的语义（移植时最容易搞错的地方）─────────────────────────
 *  上游第 5/6/7 个参数是：
 *
 *    J_jpx_jp  : d(连杆 i 的 6 维位姿) / d(关节角 q)      → 每个 6×dof
 *    J_jvx_jp  : d(连杆 i 的 3 维线速度) / d(关节角 q)    → 每个 3×dof
 *    J_jvx_jv  : d(连杆 i 的 3 维线速度) / d(关节速度 v)  → 每个 3×dof（就是 J 本身）
 *
 *  gtsam_test 里的旧版把第 6/7 个参数写成了 (J_jpv_jp, J_jvx_jp)，
 *  即第 6 位含义与上游相反。因为三者类型完全相同（都是 vector<Matrix>），
 *  写错位置编译不报错、运行期静默算错 —— 所以这里**严格恢复上游顺序**。
 *
 *  GPMP2 的避障因子只用到 J_jpx_jp（经 RobotModel 间接用），
 *  但既然要搬，就按上游完整签名搬，避免以后逐个踩坑。
 **/

#pragma once

#include <gpmp2/config.h>
#include <gpmp2/base/OptionalRef.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

#include <cstddef>
#include <vector>

namespace gpmp2 {

/**
 * 运动学抽象基类。模板参数是系统位姿与速度状态类型：
 *   - 关节型机械臂：POSE = VELOCITY = gtsam::Vector（见 Arm）
 *   - 移动底盘：    POSE = Pose2, VELOCITY = Vector
 */
template <class POSE, class VELOCITY>
class ForwardKinematics {
 private:
  std::size_t dof_;       ///< 系统自由度
  std::size_t nr_links_;  ///< 连杆数（用于输出的矩阵宽度）

 public:
  /// 类型导出，RobotModel 靠这个拿到 Pose / Velocity
  typedef POSE Pose;
  typedef VELOCITY Velocity;

  /// 默认构造，留给反序列化 / 派生类委托构造
  ForwardKinematics() : dof_(0), nr_links_(0) {}

  ForwardKinematics(std::size_t dof, std::size_t nr_links)
      : dof_(dof), nr_links_(nr_links) {}

  virtual ~ForwardKinematics() {}

  /**
   *  正运动学：配置空间 → 三维工作空间
   *  速度运动学：可选，配置空间速度 → 工作空间线速度（不含角速度）
   *
   *  @param jp        配置空间位姿
   *  @param jv        配置空间速度（可选，只在需要 jvx 时才用）
   *  @param jpx       输出：各连杆在工作空间的位姿
   *  @param jvx       输出：各连杆在工作空间的线速度（可选）
   *  @param J_jpx_jp  输出：位姿对关节角的雅可比（可选）
   *  @param J_jvx_jp  输出：线速度对关节角的雅可比（可选）
   *  @param J_jvx_jv  输出：线速度对关节速度的雅可比（可选）
   **/
  virtual void forwardKinematics(
      const Pose& jp,
      OptionalRef<const Velocity> jv,
      std::vector<gtsam::Pose3>& jpx,
      OptionalRef<std::vector<gtsam::Vector3>> jvx,
      OptionalRef<std::vector<gtsam::Matrix>> J_jpx_jp = nullptr,
      OptionalRef<std::vector<gtsam::Matrix>> J_jvx_jp = nullptr,
      OptionalRef<std::vector<gtsam::Matrix>> J_jvx_jv = nullptr) const = 0;

  /**
   * 矩阵包装版本（上游用于 matlab 接口），不提供雅可比
   * 输出矩阵每列是一个连杆：6×N（yaw/pitch/roll + xyz）、3×N、3×N
   */
  gtsam::Matrix forwardKinematicsPose(const Pose& jp) const;
  gtsam::Matrix forwardKinematicsPosition(const Pose& jp) const;
  gtsam::Matrix forwardKinematicsVel(const Pose& jp, const Velocity& jv) const;

  /// accesses
  std::size_t dof() const { return dof_; }
  std::size_t nr_links() const { return nr_links_; }
};

}  // namespace gpmp2

#include <gpmp2/kinematics/ForwardKinematics-inl.h>
