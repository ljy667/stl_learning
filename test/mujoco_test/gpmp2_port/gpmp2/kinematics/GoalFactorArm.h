/**
 *  @file  GoalFactorArm.h
 *  @brief 末端位置目标因子：把最后一个连杆的原点拉向一个三维点
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/GoalFactorArm.h
 *
 *  === 去 Boost 化的 3 处改动 ===
 *   1) boost::optional<gtsam::Matrix&> -> gtsam::OptionalMatrixType（即 Matrix*）
 *   2) boost::shared_ptr<This>         -> std::shared_ptr<This>
 *   3) boost::serialization 整段        -> 删除
 *  数学实现零改动。
 *
 *  === 理论 ===
 *  一元因子，只挂在某个位姿变量 x_i 上。残差是「末端点与目标的差」：
 *
 *      e(q) = p_end(q) - p_goal        ∈ R^3
 *
 *  其中 p_end(q) = jpx[dof-1].translation()，即最后一个 DH 帧的原点。
 *  代价 = 0.5 * e^T Σ^-1 e，Σ = σ²I。
 *
 *  === 雅可比的链式法则（本文件的核心）===
 *
 *      de/dq = (dp_end/dT_end) · (dT_end/dq)
 *            = Hpp (3×6)      · J_jpx_jp[dof-1] (6×dof)
 *
 *  Hpp 由 Pose3::translation(Hpp) 直接给出，J_jpx_jp 由 Arm::forwardKinematics
 *  一并算出，所以整个过程**不需要数值差分**。
 *
 *  === 语义说明 ===
 *  这个因子只约束位置，不管姿态。所以它等价于「位置 IK」：
 *  只要把它挂在轨迹末端的位姿变量上，优化器就会把末端拉到目标点。
 *  需要完整位姿约束请用 GaussianPriorWorkspacePose。
 *
 *  ⚠ σ 的取法：
 *   σ 小 → 硬约束（近似 IK，但目标不可达时会和 GP 先验打架，可能震荡）
 *   σ 大 → 软约束（更像"尽量靠近"，鲁棒）
 *  上游典型用法：作为轨迹末端的 goal 约束，σ 取 0.01~0.1 量级。
 **/

#pragma once

#include <gpmp2/kinematics/Arm.h>

// 本机 GTSAM 把 NoiseModelFactor1..6 统一成 NoiseModelFactorN 的宏别名
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose3.h>

#include <iostream>
#include <memory>
#include <vector>

namespace gpmp2 {

/**
 * unary factor connect to the last pose in arm configuration space
 */
class GoalFactorArm : public gtsam::NoiseModelFactor1<gtsam::Vector> {

private:
  typedef GoalFactorArm This;
  typedef gtsam::NoiseModelFactor1<gtsam::Vector> Base;

  // arm
  Arm arm_;

  // destination point
  gtsam::Point3 dest_point_;

public:

  /// shorthand for a smart pointer to a factor
  typedef std::shared_ptr<This> shared_ptr;

  GoalFactorArm() {}  /* Default constructor do nothing */

  /**
   * Constructor
   * @param poseKey    要约束的位姿变量
   * @param cost_model 代价协方差（σ 越小越硬）
   * @param arm        机械臂 FK 模型
   * @param dest_point 末端目标点（相对 base_link）
   */
  GoalFactorArm(gtsam::Key poseKey, const gtsam::SharedNoiseModel& cost_model,
      const Arm& arm, const gtsam::Point3& dest_point) :
        Base(cost_model, poseKey), arm_(arm), dest_point_(dest_point) {}

  ~GoalFactorArm() override {}

  /**
   * 误差函数：末端点与目标的差（3 维）
   * 雅可比 = Hpp(3×6) * J_jpx_jp[dof-1](6×dof) = 3×dof
   */
  gtsam::Vector evaluateError(
      const gtsam::Vector& conf,
      gtsam::OptionalMatrixType H1 = nullptr) const override {

    using namespace gtsam;

    // FK + 位姿雅可比（jvx / J_jvx_* 都不需要，传 nullptr 省计算）
    std::vector<Pose3> joint_pos;
    std::vector<Matrix> J_jpx_jp;
    arm_.forwardKinematics(conf, nullptr, joint_pos, nullptr, J_jpx_jp);

    if (H1) {
      Matrix36 Hpp;   // d(translation)/d(pose) = 3×6
      Point3 end_point = joint_pos[arm_.dof() - 1].translation(Hpp);
      *H1 = Hpp * J_jpx_jp[arm_.dof() - 1];
      // 本机 GTSAM 里 Point3 就是 Vector3（Eigen 定长向量），
      // 上游写的 .vector() 在这版不存在，直接相减即可
      return end_point - dest_point_;

    } else {
      return joint_pos[arm_.dof() - 1].translation() - dest_point_;
    }
  }

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /** print contents */
  void print(const std::string& s = "",
             const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "GoalFactorArm :" << std::endl;
    Base::print("", keyFormatter);
    std::cout << "dest : (" << dest_point_.x() << ", " << dest_point_.y()
              << ", " << dest_point_.z() << ")" << std::endl;
  }

  /// 供测试/调试读取
  const gtsam::Point3& destPoint() const { return dest_point_; }
  const Arm& arm() const { return arm_; }
};

}  // namespace gpmp2
