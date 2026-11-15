/**
 *  @file  GaussianProcessPriorLinear.h
 *  @brief 线性 GP 先验因子（四变量因子）
 *
 *  移植来源：src/extend/gpmp2/gpmp2/gp/GaussianProcessPriorLinear.h
 *
 *  === 去 Boost 化的 4 处改动 ===
 *   1) boost::optional<gtsam::Matrix&>  -> gtsam::OptionalMatrixType
 *      （本机 GTSAM 的 OptionalMatrixType 就是 Matrix*，见
 *        gtsam/nonlinear/NonlinearFactor.h:56）
 *   2) boost::static_pointer_cast       -> std::static_pointer_cast
 *   3) boost::serialization 整段         -> 删除
 *   4) boost/lexical_cast.hpp            -> 删除
 *  数学实现零改动。
 *
 *  === 理论 ===
 *  状态 x_i = [q_i; v_i]  ∈ R^{2*dof}
 *  残差   e_i = Phi(dt) * x_i - x_{i+1}
 *             = [ q_i + dt*v_i - q_{i+1} ]
 *               [ v_i          - v_{i+1} ]
 *  噪声模型 = N(0, Q(dt))，所以这个因子的代价是 0.5 * e^T Q^-1 e。
 *
 *  注意：evaluateError() 返回的是 **未加权残差 e**，
 *  加权由 GTSAM 的 NoiseModelFactor 基类完成。千万不要在这里再乘 Q^-1。
 **/

#pragma once

#include <gpmp2/gp/GPutils.h>

#include <gtsam/geometry/concepts.h>
// 本机 GTSAM 把 NoiseModelFactor1..6 统一成了 NoiseModelFactorN 的宏别名，
// 定义在 NoiseModelFactorN.h 里（没有单独的 NoiseModelFactor.h）。
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/base/Testable.h>

#include <memory>
#include <iostream>

namespace gpmp2 {

/**
 * 4-way factor for Gaussian Process prior factor, linear version
 */
class GaussianProcessPriorLinear : public gtsam::NoiseModelFactor4<
    gtsam::Vector, gtsam::Vector, gtsam::Vector, gtsam::Vector> {

private:
  size_t dof_;
  double delta_t_;

  typedef GaussianProcessPriorLinear This;
  typedef gtsam::NoiseModelFactor4<gtsam::Vector, gtsam::Vector, gtsam::Vector,
      gtsam::Vector> Base;

public:

  /// Default constructor（不用于序列化，仅便于放进容器）
  GaussianProcessPriorLinear() : dof_(0), delta_t_(0.0) {}

  /// Constructor
  /// @param delta_t is the time between the two states
  GaussianProcessPriorLinear(gtsam::Key poseKey1, gtsam::Key velKey1,
      gtsam::Key poseKey2, gtsam::Key velKey2,
      double delta_t, const gtsam::SharedNoiseModel Qc_model) :
        Base(gtsam::noiseModel::Gaussian::Covariance(calcQ(getQc(Qc_model), delta_t)),
        poseKey1, velKey1, poseKey2, velKey2), dof_(Qc_model->dim()),
        delta_t_(delta_t) {}

  ~GaussianProcessPriorLinear() override {}

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /**
   * 因子残差 e = Phi*[q1;v1] - [q2;v2]，以及它对四个变量的常数雅可比：
   *   de/dq1 = [ I ; 0 ]      de/dv1 = [ dt*I ;  I ]
   *   de/dq2 = [ -I; 0 ]      de/dv2 = [  0   ; -I ]
   * 因为 Phi 是常数矩阵，这四个雅可比与状态无关。
   */
  gtsam::Vector evaluateError(
      const gtsam::Vector& pose1, const gtsam::Vector& vel1,
      const gtsam::Vector& pose2, const gtsam::Vector& vel2,
      gtsam::OptionalMatrixType H1 = nullptr,
      gtsam::OptionalMatrixType H2 = nullptr,
      gtsam::OptionalMatrixType H3 = nullptr,
      gtsam::OptionalMatrixType H4 = nullptr) const override {

    // state vector
    gtsam::Vector x1 = (gtsam::Vector(2*dof_) << pose1, vel1).finished();
    gtsam::Vector x2 = (gtsam::Vector(2*dof_) << pose2, vel2).finished();

    // Jacobians
    if (H1) *H1 = (gtsam::Matrix(2*dof_, dof_) << gtsam::Matrix::Identity(dof_, dof_),
        gtsam::Matrix::Zero(dof_, dof_)).finished();
    if (H2) *H2 = (gtsam::Matrix(2*dof_, dof_) << delta_t_ * gtsam::Matrix::Identity(dof_, dof_),
        gtsam::Matrix::Identity(dof_, dof_)).finished();
    if (H3) *H3 = (gtsam::Matrix(2*dof_, dof_) << -1.0 * gtsam::Matrix::Identity(dof_, dof_),
        gtsam::Matrix::Zero(dof_, dof_)).finished();
    if (H4) *H4 = (gtsam::Matrix(2*dof_, dof_) << gtsam::Matrix::Zero(dof_, dof_),
        -1.0 * gtsam::Matrix::Identity(dof_, dof_)).finished();

    // transition matrix & error
    return calcPhi(dof_, delta_t_) * x1 - x2;
  }

  /** dimensions */
  size_t dim() const { return dof_; }

  /** number of variables attached to this factor */
  size_t size() const { return 4; }

  /// 供测试/调试读取
  double delta_t() const { return delta_t_; }

  /** equals specialized to this factor */
  bool equals(const gtsam::NonlinearFactor& expected, double tol = 1e-9) const override {
    const This *e = dynamic_cast<const This*>(&expected);
    return e != NULL && Base::equals(*e, tol) && fabs(this->delta_t_ - e->delta_t_) < tol;
  }

  /** print contents */
  void print(const std::string& s = "",
             const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "4-way Gaussian Process Factor Linear(" << dof_ << ")" << std::endl;
    Base::print("", keyFormatter);
  }
};

} // namespace gpmp2
