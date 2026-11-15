/**
 *  @file  GPutils.cpp
 *  @brief getQc 的实现
 *
 *  移植来源：src/extend/gpmp2/gpmp2/gp/GPutils.cpp
 *  移植改动：无。
 *
 *  理论：GTSAM 的 Gaussian 噪声模型内部存的是 R，满足
 *      Sigma = R^T * R        （R 是信息矩阵的上三角，Sigma 是协方差）
 *  因此
 *      Qc = Sigma = (R^T R)^-1
 *  也就是说：传 noiseModel::Gaussian::Covariance(M) 进来，Qc 就等于 M。
 *  传 noiseModel::Unit::Create(d) 进来，Qc 就是单位阵。
 **/

#include <gpmp2/gp/GPutils.h>

using namespace gtsam;

namespace gpmp2 {

Matrix getQc(const SharedNoiseModel Qc_model) {
  noiseModel::Gaussian *Gassian_model =
      dynamic_cast<noiseModel::Gaussian*>(Qc_model.get());
  return (Gassian_model->R().transpose() * Gassian_model->R()).inverse();
}

} // namespace gpmp2
