/**
 *  @file  Arm.h
 *  @brief 用 DH 参数描述的串联机械臂：正运动学 + 解析雅可比
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/Arm.h + Arm.cpp
 *  移植改动：仅 boost::optional → OptionalRef，boost::none → nullptr；
 *            **数学与雅可比推导零改动**（含 gtsam_test 里补的中文推导注释）。
 *
 *  ── DH 约定 ──────────────────────────────────────────────────────
 *  标准 DH，单步变换：
 *
 *      A_i = Rz(theta_i + bias_i) · Tz(d_i) · Tx(a_i) · Rx(alpha_i)
 *
 *  代码里拆成两半：
 *    · 与关节角有关的部分   Rz(theta + bias)              ← getJointTrans 的前半
 *    · 与关节角无关的固定部分 Tz(d)·Tx(a)·Rx(alpha)       ← link_trans_notheta_[i]
 *
 *  这样 getH(i,theta) = Rz(theta+bias) * link_trans_notheta_[i]，
 *  对 theta 求导只需把 Rz 换成 dRz（见 getdh），非常干净。
 *
 *  ── 关于 J2-J3 平行四连杆耦合（重要，别在这里做补偿）────────────────────
 *  本类的 q 就是 **MJCF 的 qpos**（已通过 1e-11 交叉验证）。
 *  发那科 J2/J3 的四连杆耦合只存在于「示教器角度 ↔ actuator 指令」这一层，
 *  在规划器里 q 与 MuJoCo qpos 一一对应，**不需要也不应该**做耦合补偿。
 *  补偿只在把规划结果发给执行层（basic.cpp / 实机）时做一次。
 **/

#pragma once

#include <gpmp2/config.h>
#include <gpmp2/base/OptionalRef.h>
#include <gpmp2/kinematics/ForwardKinematics.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

#include <cassert>
#include <cmath>
#include <cstddef>
#include <vector>

namespace gpmp2 {

/**
 * 串联机械臂抽象类，只由 DH 参数决定几何，不包含任何物理（质量/外形）信息。
 * 物理外形由 RobotModel 用碰撞球叠加。
 */
class GPMP2_EXPORT Arm : public ForwardKinematics<gtsam::Vector, gtsam::Vector> {
 private:
  typedef ForwardKinematics<gtsam::Vector, gtsam::Vector> Base;

  gtsam::Vector a_, alpha_, d_;     ///< 原始 DH 参数
  mutable gtsam::Pose3 base_pose_;  ///< 第一个连杆的基座位姿（允许 const 下修改）
  gtsam::Vector theta_bias_;        ///< 各关节零位偏差

  /* theta_bias 的物理意义：
     机器人机械装配误差、编码器安装角度、机械间隙，都会让
     「编码器读数 = 真实关节转角 + 一个固定零位偏差」。
     DH 推导时如果选择的 X 轴方向与关节编码器零位不一致，就体现为 bias。
     对 R-1000iA，bias 里 J2 = -90°、J5 = 180°，来自 DH 框架选择而非机械误差。 */

  std::vector<gtsam::Pose3> link_trans_notheta_;  ///< 各连杆不含 theta 的固定变换

 public:
  /// 默认构造，什么都不做（留给反序列化）
  Arm() {}

  Arm(std::size_t dof, const gtsam::Vector& a, const gtsam::Vector& alpha,
      const gtsam::Vector& d)
      : Arm(dof, a, alpha, d, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 0)),
            gtsam::Vector::Zero(static_cast<Eigen::Index>(dof))) {}

  Arm(std::size_t dof, const gtsam::Vector& a, const gtsam::Vector& alpha,
      const gtsam::Vector& d, const gtsam::Pose3& base_pose)
      : Arm(dof, a, alpha, d, base_pose,
            gtsam::Vector::Zero(static_cast<Eigen::Index>(dof))) {}

  Arm(std::size_t dof, const gtsam::Vector& a, const gtsam::Vector& alpha,
      const gtsam::Vector& d, const gtsam::Pose3& base_pose,
      const gtsam::Vector& theta_bias);

  virtual ~Arm() {}

  /**
   *  正运动学 + 速度运动学 + 三个雅可比
   *
   *  @param jp        关节角 q（= MJCF qpos，弧度）
   *  @param jv        关节速度 v（可选）
   *  @param jpx       输出：各 DH 帧在工作空间的位姿
   *  @param jvx       输出：各连杆线速度（可选）
   *  @param J_jpx_jp  输出：d(位姿 6 维)/dq，每个 6×dof（可选）
   *  @param J_jvx_jp  输出：d(线速度)/dq，每个 3×dof（可选，最贵的一个）
   *  @param J_jvx_jv  输出：d(线速度)/dv，每个 3×dof（= J 本身，可选）
   **/
  void forwardKinematics(
      const gtsam::Vector& jp, OptionalRef<const gtsam::Vector> jv,
      std::vector<gtsam::Pose3>& jpx,
      OptionalRef<std::vector<gtsam::Vector3>> jvx,
      OptionalRef<std::vector<gtsam::Matrix>> J_jpx_jp = nullptr,
      OptionalRef<std::vector<gtsam::Matrix>> J_jvx_jp = nullptr,
      OptionalRef<std::vector<gtsam::Matrix>> J_jvx_jv = nullptr) const override;

  /// 在 const 函数里改基座位姿（底盘被拖动后重新规划时会用到）
  void updateBasePose(const gtsam::Pose3& p) const { base_pose_ = p; }

  /// accesses
  const gtsam::Vector& a() const { return a_; }
  const gtsam::Vector& d() const { return d_; }
  const gtsam::Vector& alpha() const { return alpha_; }
  const gtsam::Vector& theta_bias() const { return theta_bias_; }
  const gtsam::Pose3& base_pose() const { return base_pose_; }

 private:
  /// 第 i 个关节转过 theta 后的总变换 = Rz(theta+bias) · 固定几何
  gtsam::Pose3 getJointTrans(std::size_t i, double theta) const {
    assert(i < dof());
    // 每个连杆坐标系的 z 轴都与旋转平面垂直 —— 所有关节都是绕自身 z 轴转
    return gtsam::Pose3(gtsam::Rot3::Rz(theta + theta_bias_(static_cast<Eigen::Index>(i))),
                        gtsam::Point3(0, 0, 0)) *
           link_trans_notheta_[i];
  }

  gtsam::Matrix4 getH(std::size_t i, double theta) const {
    return getJointTrans(i, theta).matrix();
  }

  /// dH/dtheta：只有 Rz 部分依赖 theta，所以把 Rz 换成 dRz 再右乘固定几何
  gtsam::Matrix4 getdh(std::size_t i, double theta) const {
    assert(i < dof());
    const double c = cos(theta + theta_bias_(static_cast<Eigen::Index>(i)));
    const double s = sin(theta + theta_bias_(static_cast<Eigen::Index>(i)));
    const gtsam::Matrix4 dRot =
        (gtsam::Matrix4() << -s, -c, 0, 0,
                               c, -s, 0, 0,
                               0,  0, 0, 0,
                               0,  0, 0, 0)
            .finished();
    return dRot * link_trans_notheta_[i].matrix();
  }

  /*  雅可比第 j 列：关节 j 转动对连杆 i 上一点的线速度贡献
   *
   *      刚体绕轴转动时  v = ω × r
   *      ω = z_j · θ̇  ，  r = P_i − P_j
   *      ⇒ v = z_j × (P_i − P_j) · θ̇
   *      而 v = J · θ̇  ⇒  Jv_j = z_j × (P_i − P_j)
   *
   *  Hoi：基座 → 连杆 i 的齐次变换（取第 3 列 = P_i）
   *  Hoj：基座 → 关节 j 的齐次变换（取第 2 列 = z_j，第 3 列 = P_j）
   *  叉乘用反对称矩阵实现：a × b = skewSymmetric(a) * b
   */
  gtsam::Vector3 getJvj(const gtsam::Matrix4& Hoi, const gtsam::Matrix4& Hoj) const {
    return gtsam::skewSymmetric(Hoj.col(2).head<3>()) *
           (Hoi.col(3).head<3>() - Hoj.col(3).head<3>());
  }

  /// dJv_j/dtheta = z_j×(dP_i−dP_j) + dz_j×(P_i−P_j)（乘积法则）
  gtsam::Vector3 getdJvj(const gtsam::Matrix4& Hoi, const gtsam::Matrix4& Hoj,
                         const gtsam::Matrix4& dHoi, const gtsam::Matrix4& dHoj) const {
    return gtsam::skewSymmetric(Hoj.col(2).head<3>()) *
               (dHoi.col(3).head<3>() - dHoj.col(3).head<3>()) +
           gtsam::skewSymmetric(dHoj.col(2).head<3>()) *
               (Hoi.col(3).head<3>() - Hoj.col(3).head<3>());
  }
};

}  // namespace gpmp2
