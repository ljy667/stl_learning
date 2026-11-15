/**
 *  @file  GaussianProcessInterpolatorLinear.h
 *  @brief 线性 GP 插值器：由两个支撑状态求区间内任意时刻的状态
 *
 *  移植来源：src/extend/gpmp2/gpmp2/gp/GaussianProcessInterpolatorLinear.h
 *
 *  === 去 Boost 化的改动 ===
 *   boost::optional<gtsam::Matrix&>  -> gtsam::Matrix*（nullptr 表示不输出）
 *   boost::serialization 整段        -> 删除
 *   数学实现零改动。
 *
 *  === 理论 ===
 *  给定左端 (q_i, v_i) 与右端 (q_{i+1}, v_{i+1})，区间长度 dt，查询时刻 tau：
 *      x(tau) = Lambda(tau) * x_i + Psi(tau) * x_{i+1}
 *  Lambda / Psi 的闭式见 GPutils.h（由高斯条件分布的协方差推出）。
 *
 *  端点性质（这也是移植后最先要验的东西）：
 *      Lambda(0)  = I,  Psi(0)  = 0    =>  x(0)  = x_i
 *      Lambda(dt) = 0,  Psi(dt) = I    =>  x(dt) = x_{i+1}
 *
 *  展开后，位姿部分是三次 Hermite 插值；起止速度为零时退化成
 *      q(u) = (3u^2 - 2u^3) * (q_{i+1} - q_i) + q_i,   u = tau/dt
 *  这与你 basic.cpp 里 P2P 用的余弦插值是两条不同的曲线。
 **/

#pragma once

#include <gpmp2/gp/GPutils.h>

#include <gtsam/base/Matrix.h>

#include <iostream>

namespace gpmp2 {

/**
 * 4-way factor for Gaussian Process interpolator, linear version
 * interpolate pose and velocity given consecutive poses and velocities
 */
class GaussianProcessInterpolatorLinear {

private:
  typedef GaussianProcessInterpolatorLinear This;

  size_t dof_;
  double delta_t_;   // t_{i+1} - t_i
  double tau_;       // tau - t_i（相对左端的时间，不是相对 t_0）

  gtsam::Matrix Qc_;
  gtsam::Matrix Lambda_;
  gtsam::Matrix Psi_;

public:

  /// Default constructor
  GaussianProcessInterpolatorLinear() : dof_(0), delta_t_(0.0), tau_(0.0) {}

  /**
   * Constructor
   * @param Qc_model noise model of Qc
   * @param delta_t  the time between the two states
   * @param tau      the time of interval status
   */
  GaussianProcessInterpolatorLinear(const gtsam::SharedNoiseModel Qc_model,
      double delta_t, double tau) : dof_(Qc_model->dim()), delta_t_(delta_t), tau_(tau) {

    Qc_ = getQc(Qc_model);
    Lambda_ = calcLambda(Qc_, delta_t_, tau_);
    Psi_ = calcPsi(Qc_, delta_t_, tau_);
  }

  virtual ~GaussianProcessInterpolatorLinear() {}

  /// 插值位姿（取插值状态的上半部分），可选输出对四个输入的雅可比
  gtsam::Vector interpolatePose(
      const gtsam::Vector& pose1, const gtsam::Vector& vel1,
      const gtsam::Vector& pose2, const gtsam::Vector& vel2,
      gtsam::Matrix* H1 = nullptr,
      gtsam::Matrix* H2 = nullptr,
      gtsam::Matrix* H3 = nullptr,
      gtsam::Matrix* H4 = nullptr) const {

    // state vector
    gtsam::Vector x1 = (gtsam::Vector(2*dof_) << pose1, vel1).finished();
    gtsam::Vector x2 = (gtsam::Vector(2*dof_) << pose2, vel2).finished();

    // jacobians（对输入是线性的，所以就是 Lambda / Psi 的对应块）
    if (H1) *H1 = Lambda_.block(0, 0, dof_, dof_);
    if (H2) *H2 = Lambda_.block(0, dof_, dof_, dof_);
    if (H3) *H3 = Psi_.block(0, 0, dof_, dof_);
    if (H4) *H4 = Psi_.block(0, dof_, dof_, dof_);

    // 只算上半部分（位姿）以省时间
    return Lambda_.block(0, 0, dof_, 2*dof_) * x1 + Psi_.block(0, 0, dof_, 2*dof_) * x2;
  }

  /// 把「对插值位姿的雅可比 Hpose」链式传回四个输入变量
  static void updatePoseJacobians(const gtsam::Matrix& Hpose,
      const gtsam::Matrix& Hint1, const gtsam::Matrix& Hint2,
      const gtsam::Matrix& Hint3, const gtsam::Matrix& Hint4,
      gtsam::Matrix* H1, gtsam::Matrix* H2, gtsam::Matrix* H3, gtsam::Matrix* H4) {
    if (H1) *H1 = Hpose * Hint1;
    if (H2) *H2 = Hpose * Hint2;
    if (H3) *H3 = Hpose * Hint3;
    if (H4) *H4 = Hpose * Hint4;
  }

  /// 插值速度（取插值状态的下半部分）
  gtsam::Vector interpolateVelocity(
      const gtsam::Vector& pose1, const gtsam::Vector& vel1,
      const gtsam::Vector& pose2, const gtsam::Vector& vel2,
      gtsam::Matrix* H1 = nullptr,
      gtsam::Matrix* H2 = nullptr,
      gtsam::Matrix* H3 = nullptr,
      gtsam::Matrix* H4 = nullptr) const {

    gtsam::Vector x1 = (gtsam::Vector(2*dof_) << pose1, vel1).finished();
    gtsam::Vector x2 = (gtsam::Vector(2*dof_) << pose2, vel2).finished();

    if (H1) *H1 = Lambda_.block(dof_, 0, dof_, dof_);
    if (H2) *H2 = Lambda_.block(dof_, dof_, dof_, dof_);
    if (H3) *H3 = Psi_.block(dof_, 0, dof_, dof_);
    if (H4) *H4 = Psi_.block(dof_, dof_, dof_, dof_);

    return Lambda_.block(dof_, 0, dof_, 2*dof_) * x1 + Psi_.block(dof_, 0, dof_, 2*dof_) * x2;
  }

  /** dimensions */
  size_t dim() const { return dof_; }

  /** Testables */
  bool equals(const This& expected, double tol = 1e-9) const {
    return fabs(this->delta_t_ - expected.delta_t_) < tol &&
        fabs(this->tau_ - expected.tau_) < tol &&
        gtsam::equal_with_abs_tol(this->Qc_, expected.Qc_, tol) &&
        gtsam::equal_with_abs_tol(this->Lambda_, expected.Lambda_, tol) &&
        gtsam::equal_with_abs_tol(this->Psi_, expected.Psi_, tol);
  }

  void print(const std::string& s = "") const {
    std::cout << s << "GaussianProcessInterpolatorLinear(" << dof_ << ")" << std::endl;
    std::cout << "delta_t = " << delta_t_ << ", tau = " << tau_ << std::endl;
  }
};

} // namespace gpmp2
