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

#include <cstddef>
#include <iostream>
#include <memory>
#include <vector>

namespace coll {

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
    const std::size_t n = robot_.nr_body_spheres();
    gtsam::Vector err = gtsam::Vector::Zero(static_cast<Eigen::Index>(n));

    std::vector<gtsam::Point3> centers;
    std::vector<gtsam::Matrix> J_px_jp;

    if (H) {
      *H = gtsam::Matrix::Zero(static_cast<Eigen::Index>(n),
                               static_cast<Eigen::Index>(robot_.dof()));
      robot_.sphereCenters(q, centers, J_px_jp);
    } else {
      robot_.sphereCenters(q, centers);
    }

    for (std::size_t s = 0; s < n; ++s) {
      const double total_eps = robot_.sphere_radius(s) + eps_;
      gtsam::Matrix13 Jerr;
      err(static_cast<Eigen::Index>(s)) =
          hingeLoss(centers[s], sdf_, total_eps, H ? &Jerr : nullptr);
      if (H) H->row(static_cast<Eigen::Index>(s)) = Jerr * J_px_jp[s];
    }
    return err;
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
    const std::size_t n = robot_.nr_body_spheres();
    const bool use_H = (H1 || H2 || H3 || H4);

    gtsam::Vector err = gtsam::Vector::Zero(static_cast<Eigen::Index>(n));

    // ---- ① GP 插值出中间位姿 ----
    gtsam::Vector conf;
    gtsam::Matrix Jc1, Jv1, Jc2, Jv2;
    if (use_H) {
      conf = interp_.interpolatePose(x1, v1, x2, v2, &Jc1, &Jv1, &Jc2, &Jv2);
    } else {
      conf = interp_.interpolatePose(x1, v1, x2, v2);
    }

    // ---- ② 该位姿下的球心 ----
    std::vector<gtsam::Point3> centers;
    std::vector<gtsam::Matrix> J_px_jp;
    if (use_H) {
      robot_.sphereCenters(conf, centers, J_px_jp);
    } else {
      robot_.sphereCenters(conf, centers);
    }

    // ---- ③ 逐球 hinge ----
    gtsam::Matrix Jerr_conf =
        gtsam::Matrix::Zero(static_cast<Eigen::Index>(n),
                            static_cast<Eigen::Index>(robot_.dof()));
    for (std::size_t s = 0; s < n; ++s) {
      const double total_eps = robot_.sphere_radius(s) + eps_;
      gtsam::Matrix13 Jerr;
      err(static_cast<Eigen::Index>(s)) =
          hingeLoss(centers[s], sdf_, total_eps, use_H ? &Jerr : nullptr);
      if (use_H) Jerr_conf.row(static_cast<Eigen::Index>(s)) = Jerr * J_px_jp[s];
    }

    // ---- ④ 链式传回四个变量 ----
    if (use_H) {
      Interp::updatePoseJacobians(Jerr_conf, Jc1, Jv1, Jc2, Jv2,
                                  H1, H2, H3, H4);
    }
    return err;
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
  Interp interp_;
  const gpmp2::ArmModel& robot_;
  const SdfField& sdf_;
  double eps_;
};

}  // namespace coll
