/**
 *  @file  GPutils.h
 *  @brief GP 核心矩阵：Qc / Q / Q^-1 / Phi / Lambda / Psi
 *
 *  移植来源：src/extend/gpmp2/gpmp2/gp/GPutils.h
 *  移植改动：无数学改动，只补了 <cassert>（上游靠传递包含拿到 assert）。
 *
 *  理论对应（论文 Sec.IV-A，式 26）：
 *    Phi(dt) = [ I   dt*I ]
 *              [ 0    I  ]
 *    Q(dt)   = [ dt^3/3*Qc   dt^2/2*Qc ]
 *              [ dt^2/2*Qc   dt*Qc    ]
 *  三个系数 1/3、1/2、1 来自白噪声在区间上的积分：
 *    Var(dq) = Qc*∫(dt-s)^2 ds = dt^3/3*Qc
 *    Cov(dq,dv) = Qc*∫(dt-s)  ds = dt^2/2*Qc
 *    Var(dv) = Qc*∫1         ds = dt*Qc
 **/

#pragma once

#include <gpmp2/config.h>

#include <gtsam/linear/NoiseModel.h>
#include <gtsam/base/Vector.h>
#include <gtsam/base/Matrix.h>

#include <cassert>
#include <cmath>

namespace gpmp2 {

/// 从 GTSAM 噪声模型里取出功率谱密度矩阵 Qc（= 该噪声模型的协方差）
GPMP2_EXPORT gtsam::Matrix getQc(const gtsam::SharedNoiseModel Qc_model);

/// 区间噪声协方差 Q
inline gtsam::Matrix calcQ(const gtsam::Matrix& Qc, double tau) {
  assert(Qc.rows() == Qc.cols());
  return (gtsam::Matrix(2*Qc.rows(), 2*Qc.rows()) <<
      1.0 / 3 * pow(tau, 3.0) * Qc, 1.0 / 2 * pow(tau, 2.0) * Qc,
      1.0 / 2 * pow(tau, 2.0) * Qc, tau * Qc).finished();
}

/// Q 的解析逆（闭式，避免数值求逆）
inline gtsam::Matrix calcQ_inv(const gtsam::Matrix& Qc, double tau) {
  assert(Qc.rows() == Qc.cols());
  const gtsam::Matrix Qc_inv = Qc.inverse();
  return (gtsam::Matrix(2*Qc.rows(), 2*Qc.rows()) <<
          12.0 * pow(tau, -3.0) * Qc_inv, (-6.0) * pow(tau, -2.0) * Qc_inv,
          (-6.0) * pow(tau, -2.0) * Qc_inv, 4.0 * pow(tau, -1.0) * Qc_inv).finished();
}

/// 状态转移矩阵 Phi(tau)
inline gtsam::Matrix calcPhi(size_t dof, double tau) {
  return (gtsam::Matrix(2*dof, 2*dof) <<
      gtsam::Matrix::Identity(dof, dof), tau * gtsam::Matrix::Identity(dof, dof),
      gtsam::Matrix::Zero(dof, dof), gtsam::Matrix::Identity(dof, dof)).finished();
}

/// 插值系数 Lambda(tau)：支撑点左端的权重
inline gtsam::Matrix calcLambda(const gtsam::Matrix& Qc, double delta_t, const double tau) {
  assert(Qc.rows() == Qc.cols());
  return calcPhi(Qc.rows(), tau) - calcQ(Qc, tau) * (calcPhi(Qc.rows(), delta_t - tau).transpose())
    * calcQ_inv(Qc, delta_t) * calcPhi(Qc.rows(), delta_t);
}

/// 插值系数 Psi(tau)：支撑点右端的权重
inline gtsam::Matrix calcPsi(const gtsam::Matrix& Qc, double delta_t, double tau) {
  assert(Qc.rows() == Qc.cols());
  return calcQ(Qc, tau) * (calcPhi(Qc.rows(), delta_t - tau).transpose()) * calcQ_inv(Qc, delta_t);
}

} // namespace gpmp2
