/**
 *  @file  JointLimitFactorVector.h
 *  @brief 关节限位因子（向量构型空间，一元因子）
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/JointLimitFactorVector.h
 *
 *  === 去 Boost 化的 3 处改动 ===
 *   1) boost::optional<gtsam::Matrix&>  -> gtsam::OptionalMatrixType（即 Matrix*）
 *   2) boost::shared_ptr<This>          -> std::shared_ptr<This>
 *   3) boost::serialization 整段         -> 删除
 *  数学实现零改动。
 *
 *  === 理论 ===
 *  一元因子，只挂在位姿变量 x_i 上。残差是逐关节的铰链损失：
 *      e_i = h(q_i)          （见 JointLimitCost.h）
 *  代价 = 0.5 * e^T Σ^-1 e，Σ = σ²I。
 *
 *  和 GP 先验因子的区别：
 *   · GP 先验是「四元因子」，约束相邻两个状态之间的运动一致性；
 *   · 限位是「一元因子」，只约束单个状态别跑出关节范围。
 *  两者互相独立，加在同一个变量上互不影响。
 *
 *  ⚠ σ 的取法很关键：
 *   σ 小 = 限位很硬（几乎硬约束），优化可能震荡；
 *   σ 大 = 限位很软（只是"提醒"），可能仍然越界。
 *   上游默认 σ=0.001、ε=0.001，属于很硬的设定。
 **/

#pragma once

#include <gpmp2/kinematics/JointLimitCost.h>

#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

#include <iostream>
#include <memory>
#include <stdexcept>

namespace gpmp2 {

/**
 * unary factor to apply joint limit cost to vector configuration space
 */
class JointLimitFactorVector : public gtsam::NoiseModelFactor1<gtsam::Vector> {

private:
  typedef JointLimitFactorVector This;
  typedef gtsam::NoiseModelFactor1<gtsam::Vector> Base;

  // joint limit value
  gtsam::Vector down_limit_, up_limit_;

  // hinge loss threshold
  gtsam::Vector limit_thresh_;

public:

  /// shorthand for a smart pointer to a factor
  typedef std::shared_ptr<This> shared_ptr;

  /**
   * Constructor
   * @param cost_model   joint limit cost weight（σ 越小限位越硬）
   * @param limit_thresh hinge loss threshold（软边界宽度 ε）
   */
  JointLimitFactorVector(gtsam::Key poseKey, const gtsam::SharedNoiseModel& cost_model,
      const gtsam::Vector& down_limit, const gtsam::Vector& up_limit,
      const gtsam::Vector& limit_thresh) :
      Base(cost_model, poseKey), down_limit_(down_limit), up_limit_(up_limit),
      limit_thresh_(limit_thresh) {
    // check dimensions
    if ((size_t)down_limit.size() != cost_model->dim()
        || (size_t)up_limit.size() != cost_model->dim()
        || (size_t)limit_thresh.size() != cost_model->dim())
      throw std::runtime_error("[JointLimitFactorVector] ERROR: limit vector dim does not fit.");
  }

  ~JointLimitFactorVector() override {}

  /**
   * 误差函数：逐关节铰链损失，雅可比是对角阵（对角元 = -1 / 0 / +1）
   */
  gtsam::Vector evaluateError(const gtsam::Vector& conf,
      gtsam::OptionalMatrixType H1 = nullptr) const override {

    using namespace gtsam;
    if (H1)
      *H1 = Matrix::Zero(conf.size(), conf.size());
    Vector err(conf.size());
    for (size_t i = 0; i < (size_t)conf.size(); i++) {
      if (H1) {
        double Hp;
        err(i) = hingeLossJointLimitCost(conf(i), down_limit_(i), up_limit_(i),
                                         limit_thresh_(i), &Hp);
        (*H1)(i, i) = Hp;
      } else {
        err(i) = hingeLossJointLimitCost(conf(i), down_limit_(i), up_limit_(i),
                                         limit_thresh_(i));
      }
    }
    return err;
  }

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /** print contents */
  void print(const std::string& s = "",
             const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "JointLimitFactorVector :" << std::endl;
    Base::print("", keyFormatter);
    std::cout << "Limit cost threshold : " << limit_thresh_.transpose() << std::endl;
  }

  /// 供测试/调试读取
  const gtsam::Vector& downLimit() const { return down_limit_; }
  const gtsam::Vector& upLimit() const { return up_limit_; }
  const gtsam::Vector& limitThresh() const { return limit_thresh_; }
};

}   // namespace gpmp2
