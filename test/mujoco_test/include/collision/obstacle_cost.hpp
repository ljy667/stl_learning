/**
 *  @file  obstacle_cost.hpp
 *  @brief hinge loss：把「离障碍物还有多远」变成一个可优化的残差
 *
 *  ── 公式 ────────────────────────────────────────────────────────────
 *
 *      err = 0            if d > ε        （安全，不产生任何代价）
 *      err = ε − d        otherwise       （危险，缺口越大残差越大）
 *
 *      ∂err/∂p = −∇d(p)   （只在危险区非零）
 *
 *  ── 三个容易搞错的地方 ──────────────────────────────────────────────
 *  ① **ε 不是球半径**。调用方传的是 `sphere_radius + 安全裕度`，
 *     因为 d 是「球心到障碍物的距离」，球面到障碍物的间隙是 d − radius。
 *  ② **残差是标量**。3 维位置被压成 1 维 —— 只关心「还差多远」，
 *     不关心「在哪个方向」。方向信息全在梯度里。
 *  ③ **梯度取负号**。∇d 指向「距离增加最快」的方向（远离障碍物），
 *     取负之后 J 指向「撞上去」的方向。优化器沿 −J 走就是远离。
 *
 *  ── 越界怎么办 ──────────────────────────────────────────────────────
 *  上游抛异常后 catch 返回 0，语义是「不知道距离 = 没有碰撞代价」。
 *  这里保持一致（返回 0），但**这不是真的安全**：如果 SDF 的 bbox 画小了，
 *  机械臂跑出场外就完全不受约束。实际使用时应该让 bbox 覆盖整个可达
 *  工作空间，并用 `SdfField::query()` 的返回值单独统计越界次数。
 **/

#pragma once

#include "collision/sdf_field.hpp"

#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Point3.h>

namespace coll {

/**
 * hinge loss 障碍代价。
 *
 * @param p   查询点（世界坐标）
 * @param sdf 距离场
 * @param eps 安全距离（球半径 + 裕度）
 * @param H   输出：∂err/∂p，1×3（可选）
 * @return    残差（≥ 0）
 */
inline double hingeLoss(const gtsam::Point3& p, const SdfField& sdf, double eps,
                        gtsam::Matrix13* H = nullptr) {
  gtsam::Vector3 grad;
  double d = 0.0;

  if (!sdf.query(p, &d, H ? &grad : nullptr)) {
    // 越界：当作「很远」，残差 0。见文件头的说明。
    if (H) *H = gtsam::Matrix13::Zero();
    return 0.0;
  }

  if (d > eps) {
    if (H) *H = gtsam::Matrix13::Zero();
    return 0.0;
  }

  if (H) *H = -grad.transpose();
  return eps - d;
}

}  // namespace coll
