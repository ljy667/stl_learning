/**
 *  @file  GaussianPriorWorkspacePose.h
 *  @brief 工作空间位姿高斯先验：把任意连杆的位姿拉向一个目标 Pose3
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/GaussianPriorWorkspacePose.h
 *
 *  === 去 Boost 化的 2 处改动 ===
 *   1) boost::optional<gtsam::Matrix&> -> gtsam::OptionalMatrixType
 *   2) boost::serialization 整段        -> 删除
 *   另：删除上游那个 `GaussianPriorWorkspacePose() {}` 默认构造函数 ——
 *   类里有 `const Robot&` 引用成员，引用必须初始化，默认构造是非法的
 *   （上游因为模板成员函数按需实例化才没报错，属于隐患）。
 *  数学实现零改动。
 *
 *  === 和 GoalFactorArm 的区别 ===
 *   | 项目     | GoalFactorArm        | GaussianPriorWorkspacePose   |
 *   |----------|----------------------|------------------------------|
 *   | 约束内容 | 只有位置（3 维）      | 完整位姿（6 维）              |
 *   | 作用对象 | 只能是最后一个连杆    | 任意 link_id                  |
 *   | 语义     | 硬目标（近似 IK）     | 软先验（高斯）                |
 *
 *  === 理论 ===
 *      e(q) = Log( T_goal^-1 · T_link(q) )     ∈ R^6
 *
 *  即「目标位姿到当前位姿的相对变换，取对数映射」。e = 0 当且仅当两者重合。
 *  代价 = 0.5 * e^T Σ^-1 e，Σ = σ²I（6 维）。
 *
 *  === ⚠ 雅可比最容易写错的地方（务必看）===
 *  GTSAM 4 的签名是：
 *
 *      Vector6 Pose3::logmap(const Pose3& p,
 *                            OptionalJacobian<6,6> Hself,   // 对 this（= T_goal）的导数
 *                            OptionalJacobian<6,6> Hp)      // 对 p（= T_link）的导数
 *                                                                  ↑ 我们要的是这个
 *
 *  所以必须写成 `des_pose_.logmap(T_link, nullptr, H_ep)`，
 *  H_ep 放在**第三个**参数位。如果误写成 `logmap(T_link, H_ep)`，
 *  H_ep 会被绑到 Hself 上（对目标位姿的导数，恒为单位阵附近的东西），
 *  编译不报错、结果静默错误 —— 这是移植时最危险的坑。
 *
 *  然后链式法则：
 *      de/dq = H_ep (6×6) · J_jpx_jp[link] (6×dof)   → 6×dof
 **/

#pragma once

#include <gpmp2/kinematics/RobotModel.h>

#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Pose3.h>

#include <iostream>
#include <memory>
#include <vector>

namespace gpmp2 {

/**
 * Gaussian prior defined on the workspace pose
 */
template <class ROBOT>
class GaussianPriorWorkspacePose
    : public gtsam::NoiseModelFactor1<typename ROBOT::Pose> {

public:
  typedef ROBOT Robot;
  typedef typename Robot::Pose Pose;

private:
  typedef GaussianPriorWorkspacePose This;
  typedef gtsam::NoiseModelFactor1<Pose> Base;

  const Robot& robot_;      // 引用：生命周期必须长于因子图（见下方注释）
  int joint_;               // 要约束哪个连杆（jpx 的下标）
  gtsam::Pose3 des_pose_;   // 目标位姿

public:

  /**
   * Constructor
   *
   * ⚠ robot_ 是**引用**成员，所以传入的 robot 必须活得比因子图久。
   *   典型用法：在函数里定义 ArmModel 局部变量，构造图并优化完再离开作用域 —— 安全。
   *   千万不要传一个临时对象（如 `GaussianPriorWorkspacePoseArm(k, makeArmModel(), ...)`），
   *   那样会悬垂引用。
   *
   * @param poseKey    要约束的位姿变量
   * @param robot      机器人模型（提供 fk_model()）
   * @param joint      约束哪个连杆，0..dof-1，dof-1 表示末端
   * @param des_pose   目标位姿
   * @param cost_model 代价协方差（σ 越小越硬）
   */
  GaussianPriorWorkspacePose(gtsam::Key poseKey, const Robot& robot, int joint,
      const gtsam::Pose3& des_pose, const gtsam::SharedNoiseModel& cost_model) :
        Base(cost_model, poseKey), robot_(robot), joint_(joint),
        des_pose_(des_pose) {}

  ~GaussianPriorWorkspacePose() override {}

  /**
   * 误差函数：目标位姿与当前位姿的相对变换的对数（6 维）
   * 雅可比 = H_ep(6×6) * J_jpx_jp[joint](6×dof) = 6×dof
   */
  gtsam::Vector evaluateError(
      const Pose& pose,
      gtsam::OptionalMatrixType H1 = nullptr) const override {

    using namespace gtsam;

    std::vector<Pose3> joint_pos;
    std::vector<Matrix> J_jpx_jp;
    robot_.fk_model().forwardKinematics(pose, nullptr, joint_pos, nullptr, J_jpx_jp);

    if (H1) {
      Matrix6 H_ep;   // d(logmap)/d(T_link)，注意是第三个参数位
      Vector error = des_pose_.logmap(joint_pos[joint_], nullptr, H_ep);
      *H1 = H_ep * J_jpx_jp[joint_];
      return error;
    }
    return des_pose_.logmap(joint_pos[joint_]);
  }

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /** print contents */
  void print(const std::string& s = "",
             const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "GaussianPriorWorkspacePose (joint " << joint_ << ")" << std::endl;
    Base::print("", keyFormatter);
    std::cout << "desired pose : " << des_pose_ << std::endl;
  }

  /// 供测试/调试读取
  int joint() const { return joint_; }
  const gtsam::Pose3& desiredPose() const { return des_pose_; }
};

}  // namespace gpmp2
