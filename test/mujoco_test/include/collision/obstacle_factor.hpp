/**
 *  @file  obstacle_factor.hpp
 *  @brief 避障因子：一元（每个支撑点）与四元（相邻支撑点之间插值）
 *
 *  ── 移植来源 ────────────────────────────────────────────────────────
 *    gpmp2/obstacle/ObstacleSDFFactor.h    → ObstacleSdfFactorArm
 *    gpmp2/obstacle/ObstacleSDFFactorGP.h  → ObstacleSdfFactorGPArm
 *
 *  ── 移植改动 ────────────────────────────────────────────────────────
 *    1) SignedDistanceField → coll::SdfField（连续内存 + 梯度接口）
 *    2) boost::optional<Matrix&> → gtsam::OptionalMatrixType
 *    3) boost::shared_ptr → std::static_pointer_cast
 *    4) 删掉默认构造函数：两个因子都持有 `const ArmModel&` 与 `const SdfField&`
 *       引用成员，引用必须初始化，默认构造是非法的
 *    5) 残差用 Vector::Zero 初始化（上游直接分配未初始化内存，安全区会被
 *       写 0，但越界路径下可能漏写）
 *
 *  ── 残差维度 ────────────────────────────────────────────────────────
 *  **N = 球数**，不是 3N。每个球一维标量残差（见 obstacle_cost.hpp），
 *  雅可比是 N×dof。
 *
 *  ── 为什么需要四元版本 ──────────────────────────────────────────────
 *  一元因子只在支撑点上检查。支撑点之间由 GP 插值连起来，如果障碍物
 *  比较细（比如一根柱子），两个支撑点都在安全区、中间却穿过去了，
 *  一元因子完全发现不了。
 *
 *  四元因子在相邻两个支撑点的中点（tau = dt/2）再检查一次，把这个漏洞补上。
 *  代价是每个因子多一次 GP 插值 + FK，linearize 时间大约翻倍。
 **/

#pragma once

#include "collision/obstacle_cost.hpp"
#include "collision/sdf_field.hpp"

#include <gpmp2/kinematics/ArmModel.h>
#include <gpmp2/gp/GaussianProcessInterpolatorLinear.h>

#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/linear/JacobianFactor.h>

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <utility>
#include <iostream>
#include <memory>
#include <vector>

namespace coll {

// 对外 evaluateError 仍按球编号返回完整残差。仅在线性求解时压缩全零行。
// jac 是可选输出指针。LM 试探步长只需要代价，此时传 nullptr 跳过求导。
inline gtsam::Vector SphereErrors(const gpmp2::ArmModel& robot, const SdfField& sdf,
                                  double eps, const gtsam::Vector& q,
                                  gtsam::Matrix* jac, bool compact = false) {
  std::vector<gtsam::Pose3> poses;
  std::vector<gtsam::Matrix> link_jac;
  const auto n = robot.nr_body_spheres();
  if (jac) {
    robot.fk_model().forwardKinematics(q, nullptr, poses, nullptr, link_jac);
    jac->setZero(n, robot.dof());
  } else {
    robot.fk_model().forwardKinematics(q, nullptr, poses, nullptr);
  }
  gtsam::Vector err = gtsam::Vector::Zero(n);
  Eigen::Index rows = 0;
  for (std::size_t s = 0; s < n; ++s) {
    const auto link = robot.sphere_link_id(s);
    const auto& local = robot.sphere_center_wrt_link(s);
    gtsam::Matrix13 grad;
    const double cost = hingeLoss(poses[link].transformFrom(local), sdf,
                                  robot.sphere_radius(s) + eps, jac ? &grad : nullptr);
    // 刚好落在阈值上时残差为零，但梯度可能非零，仍然保留。
    if (cost == 0 && (!jac || grad.isZero(0))) continue;
    const Eigen::Index row = compact ? rows++ : s;
    err[row] = cost;
    if (jac) {
      gtsam::Matrix36 point_jac;
      poses[link].transformFrom(local, point_jac);
      jac->row(row) = grad * (point_jac * link_jac[link]);
    }
  }
  if (compact) {
    // 即使没有球靠近障碍，也保留一行零，维持因子图的变量连接关系。
    rows = std::max<Eigen::Index>(1, rows);
    err.conservativeResize(rows);
    if (jac) jac->conservativeResize(rows, Eigen::NoChange);
  }
  return err;
}

// dynamic_cast 检查运行时类型。只有每行权重相同才能直接删行并统一白化。
// 其他噪声模型仍交由 GTSAM 原来的 linearize 处理。
inline bool CanCompact(const gtsam::NoiseModelFactor& factor, const gpmp2::ArmModel& robot) {
  const auto* model = dynamic_cast<const gtsam::noiseModel::Isotropic*>(factor.noiseModel().get());
  return model && model->dim() == robot.nr_body_spheres() && model->dim() > 0;
}

inline std::shared_ptr<gtsam::GaussianFactor> CompactFactor(
    const gtsam::NoiseModelFactor& factor, const gtsam::Vector& err,
    std::initializer_list<gtsam::Matrix*> blocks) {
  const auto& model = static_cast<const gtsam::noiseModel::Isotropic&>(*factor.noiseModel());
  const double weight = model.invsigma(0);
  std::vector<std::pair<gtsam::Key, gtsam::Matrix>> terms;
  for (auto* block : blocks) {
    *block *= weight;
    terms.emplace_back(factor.keys()[terms.size()], std::move(*block));
  }
  const gtsam::Vector rhs = -weight * err;
  return std::make_shared<gtsam::JacobianFactor>(terms, rhs);
}

/**
 * 一元避障因子：约束单个位姿变量。
 *
 *      err[s] = hinge(球心_s(q), sdf, 半径_s + ε)
 *      H.row(s) = (∂err/∂p)(1×3) · (∂p/∂q)(3×dof)
 */
class ObstacleSdfFactorArm
    : public gtsam::NoiseModelFactor1<gtsam::Vector> {
 public:
  typedef ObstacleSdfFactorArm This;
  typedef gtsam::NoiseModelFactor1<gtsam::Vector> Base;

  /**
   * @param key       位姿变量
   * @param robot     机器人模型（提供 sphereCenters），**生命周期必须长于因子图**
   * @param sdf       距离场，同样必须长于因子图
   * @param eps       安全裕度（米）。实际阈值是 sphere_radius + eps
   * @param cost_sigma 噪声模型，维度 = 球数
   */
  ObstacleSdfFactorArm(gtsam::Key key, const gpmp2::ArmModel& robot,
                       const SdfField& sdf, double eps,
                       const gtsam::SharedNoiseModel& cost_sigma)
      : Base(cost_sigma, key), robot_(robot), sdf_(sdf), eps_(eps) {}

  ~ObstacleSdfFactorArm() override {}

  gtsam::Vector evaluateError(
      const gtsam::Vector& q,
      gtsam::OptionalMatrixType H = nullptr) const override {
    return SphereErrors(robot_, sdf_, eps_, q, H);
  }

  std::shared_ptr<gtsam::GaussianFactor> linearize(const gtsam::Values& x) const override {
    if (!CanCompact(*this, robot_)) return Base::linearize(x);
    if (!active(x)) return nullptr;
    gtsam::Matrix jac;
    const auto err = SphereErrors(robot_, sdf_, eps_, x.at<gtsam::Vector>(keys()[0]),
                                  &jac, true);
    return CompactFactor(*this, err, {&jac});
  }

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  void print(const std::string& s = "",
             const gtsam::KeyFormatter& kf = gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "ObstacleSdfFactorArm (" << robot_.nr_body_spheres()
              << " spheres, eps=" << eps_ << ")" << std::endl;
    Base::print("", kf);
  }

 private:
  const gpmp2::ArmModel& robot_;
  const SdfField& sdf_;
  double eps_;
};

/**
 * 四元避障因子：在相邻两个支撑点之间插值检查。
 *
 *      conf = GP.interpolatePose(x1, v1, x2, v2)
 *      err  = hinge(球心(conf), sdf, 半径 + ε)
 *
 * 雅可比链：
 *      Jerr_conf (N×dof)  ←  −∇d · J_px_jp
 *      Jerr_x1   (N×dof)  ←  Jerr_conf · Λ_pose
 *      ...
 *  由 GPBase::updatePoseJacobians 一次算完。
 */
class ObstacleSdfFactorGPArm
    : public gtsam::NoiseModelFactor4<gtsam::Vector, gtsam::Vector,
                                      gtsam::Vector, gtsam::Vector> {
 public:
  typedef ObstacleSdfFactorGPArm This;
  typedef gtsam::NoiseModelFactor4<gtsam::Vector, gtsam::Vector,
                                   gtsam::Vector, gtsam::Vector> Base;
  typedef gpmp2::GaussianProcessInterpolatorLinear Interp;

  /**
   * @param pose1Key, vel1Key, pose2Key, vel2Key  四个变量
   * @param robot      机器人模型
   * @param sdf        距离场
   * @param eps        安全裕度
   * @param cost_sigma 噪声模型（维度 = 球数）
   * @param Qc_model   GP 的 Qc 噪声模型（维度 = dof）
   * @param delta_t    支撑点间隔
   * @param tau        插值时刻（相对左端）。默认 0 表示用 delta_t/2
   */
  ObstacleSdfFactorGPArm(gtsam::Key pose1Key, gtsam::Key vel1Key,
                         gtsam::Key pose2Key, gtsam::Key vel2Key,
                         const gpmp2::ArmModel& robot, const SdfField& sdf,
                         double eps, const gtsam::SharedNoiseModel& cost_sigma,
                         const gtsam::SharedNoiseModel& Qc_model,
                         double delta_t, double tau = -1.0)
      : Base(cost_sigma, pose1Key, vel1Key, pose2Key, vel2Key),
        interp_(Qc_model, delta_t, (tau < 0.0) ? 0.5 * delta_t : tau),
        robot_(robot), sdf_(sdf), eps_(eps) {}

  ~ObstacleSdfFactorGPArm() override {}

  gtsam::Vector evaluateError(
      const gtsam::Vector& x1, const gtsam::Vector& v1,
      const gtsam::Vector& x2, const gtsam::Vector& v2,
      gtsam::OptionalMatrixType H1 = nullptr,
      gtsam::OptionalMatrixType H2 = nullptr,
      gtsam::OptionalMatrixType H3 = nullptr,
      gtsam::OptionalMatrixType H4 = nullptr) const override {
    return Evaluate(x1, v1, x2, v2, H1, H2, H3, H4, false);
  }

  std::shared_ptr<gtsam::GaussianFactor> linearize(const gtsam::Values& x) const override {
    if (!CanCompact(*this, robot_)) return Base::linearize(x);
    if (!active(x)) return nullptr;
    gtsam::Matrix a, b, c, d;
    const auto err = Evaluate(x.at<gtsam::Vector>(keys()[0]), x.at<gtsam::Vector>(keys()[1]),
                              x.at<gtsam::Vector>(keys()[2]), x.at<gtsam::Vector>(keys()[3]),
                              &a, &b, &c, &d, true);
    return CompactFactor(*this, err, {&a, &b, &c, &d});
  }

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  void print(const std::string& s = "",
             const gtsam::KeyFormatter& kf = gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "ObstacleSdfFactorGPArm (" << robot_.nr_body_spheres()
              << " spheres, eps=" << eps_ << ")" << std::endl;
    Base::print("", kf);
  }

 private:
  // 先压缩球对应的行，再把雅可比传给四个变量，避免复制四份大零矩阵。
  gtsam::Vector Evaluate(const gtsam::Vector& x1, const gtsam::Vector& v1,
                         const gtsam::Vector& x2, const gtsam::Vector& v2,
                         gtsam::Matrix* h1, gtsam::Matrix* h2, gtsam::Matrix* h3,
                         gtsam::Matrix* h4, bool compact) const {
    if (!(h1 || h2 || h3 || h4)) {
      return SphereErrors(robot_, sdf_, eps_, interp_.interpolatePose(x1, v1, x2, v2), nullptr);
    }
    gtsam::Matrix a, b, c, d, jac;
    const auto q = interp_.interpolatePose(x1, v1, x2, v2, &a, &b, &c, &d);
    auto err = SphereErrors(robot_, sdf_, eps_, q, &jac, compact);
    Interp::updatePoseJacobians(jac, a, b, c, d, h1, h2, h3, h4);
    return err;
  }

  Interp interp_;
  const gpmp2::ArmModel& robot_;
  const SdfField& sdf_;
  double eps_;
};

}  // namespace coll
