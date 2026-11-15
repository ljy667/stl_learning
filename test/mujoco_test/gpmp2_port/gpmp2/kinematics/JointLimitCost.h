/**
 *  @file  JointLimitCost.h
 *  @brief 关节限位的铰链损失（hinge loss）
 *
 *  移植来源：src/extend/gpmp2/gpmp2/kinematics/JointLimitCost.h
 *  移植改动：boost::optional<double&> -> double*（nullptr 表示不输出导数）
 *  数学实现零改动。
 *
 *  === 理论 ===
 *  论文式 (24) 的铰链损失，把「越界多少」当作代价：
 *
 *                ⎧ down + ε - p        p < down + ε   （越过下界，残差 > 0）
 *      h(p) =    ⎨ 0                    down + ε ≤ p ≤ up - ε  （安全区，无代价）
 *                ⎩ p - up + ε          p > up - ε     （越过上界，残差 > 0）
 *
 *  ε = thresh 是「软边界宽度」：在离限位还剩 ε 的时候就开始惩罚，
 *  而不是撞到限位才惩罚。这样优化器有提前量，不会一头撞上去。
 *
 *  注意符号：越下界时残差为正（down + ε - p > 0），越上界时残差也为正
 *  （p - up + ε > 0）。所以两边都是「正的惩罚量」，平方后都变大。
 *  导数 H_p = -1（下界侧）/ 0（安全区）/ +1（上界侧）。
 **/

#pragma once

namespace gpmp2 {

/**
 * 单关节铰链损失
 * @param p          当前关节角（弧度）
 * @param down_limit 下界
 * @param up_limit   上界
 * @param thresh     软边界宽度 ε
 * @param H_p        可选输出：dh/dp（-1 / 0 / +1）
 * @return 残差 h(p)，安全区为 0
 */
inline double hingeLossJointLimitCost(double p, double down_limit, double up_limit,
    double thresh, double* H_p = nullptr) {

  if (p < down_limit + thresh) {
    if (H_p) *H_p = -1.0;
    return down_limit + thresh - p;

  } else if (p <= up_limit - thresh) {
    if (H_p) *H_p = 0.0;
    return 0.0;

  } else {
    if (H_p) *H_p = 1.0;
    return p - up_limit + thresh;
  }
}

}  // namespace gpmp2
